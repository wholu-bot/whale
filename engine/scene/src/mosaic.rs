//! Mosaic world streaming: a uniform cell grid, cell payload sources,
//! the HLOD handoff fade state, and the streaming service that loads,
//! commits, evicts, and unloads cells around a set of focuses under
//! per-update budgets.
//!
//! Threading contract: the source is read on worker threads; everything
//! else (scene mutation, cell state, ownership, HLOD) happens on the
//! calling thread. `update()` is therefore the only place a loaded cell
//! touches the scene, and `flush()` is the blocking equivalent for tests
//! and load screens.
//!
//! Cell payloads are WHLS binary documents (the crate's canonical scene
//! format): workers parse the document header for the entity count,
//! commits apply the document additively to the scene, and saves write
//! the cell's owned entities back as a filtered document. This mirrors
//! the C++ lane's prepared-scene pipeline with the crate's binary
//! format in place of the JSON document.

use crate::binary::BinaryWriter;
use crate::binary_scene::{build_into, parse_document, K_SCENE_FORMAT_VERSION, K_SCENE_MAGIC};
use crate::components::{HiddenTag, NameComponent};
use crate::entity::{Entity, K_INVALID_ENTITY, K_INVALID_SERIAL_ENTITY};
use crate::math::{Aabb, Vec3};
use crate::registry::Scene;
use crate::streaming::StreamingFocus;
use crate::world_asset::WorldAsset;
use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Instant;

// ---------------------------------------------------------------------------
// Grid
// ---------------------------------------------------------------------------

/// Integer cell coordinate on the XZ plane. World Y is not partitioned:
/// a cell spans the configured vertical slab and streaming is 2D.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct CellCoord {
    pub x: i32,
    pub z: i32,
}

/// The C++ lane's cell hash (murmur finalizer over the packed pair),
/// kept identical so hash-derived keys (upload plan keys) match.
pub fn cell_coord_hash(coord: CellCoord) -> usize {
    let mut hash = ((coord.x as u32 as u64) << 32) | coord.z as u32 as u64;
    hash ^= hash >> 33;
    hash = hash.wrapping_mul(0xff51_afd7_ed55_8ccd);
    hash ^= hash >> 33;
    hash as usize
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CellGridConfig {
    /// Metres. 256 m matches common large-world Mosaic grids and gives
    /// a 4.096 km square from the default 16 x 16 cell count.
    pub cell_size: f32,
    pub cells_x: i32,
    pub cells_z: i32,
    /// World position of the cell (0, 0) minimum corner.
    pub origin_x: f32,
    pub origin_z: f32,
    /// Vertical slab used by cell_bounds and HLOD proxy handoff.
    pub min_y: f32,
    pub max_y: f32,
}
impl Default for CellGridConfig {
    fn default() -> Self {
        Self {
            cell_size: 256.0,
            cells_x: 16,
            cells_z: 16,
            origin_x: 0.0,
            origin_z: 0.0,
            min_y: -1024.0,
            max_y: 1024.0,
        }
    }
}

const MAX_CELLS_PER_AXIS: i32 = 4096;

fn clamp_cell_axis(value: i32) -> i32 {
    value.clamp(1, MAX_CELLS_PER_AXIS)
}

/// Uniform 2D cell grid. Coordinates outside [0, cells) are valid inputs
/// to `cell_at` (streaming sources may sit outside the authored world)
/// but are rejected by `contains` and are never produced by
/// `cells_in_radius`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CellGrid {
    config: CellGridConfig,
}

impl Default for CellGrid {
    fn default() -> Self {
        Self::new(CellGridConfig::default())
    }
}

impl CellGrid {
    pub fn new(mut config: CellGridConfig) -> Self {
        config.cell_size = if config.cell_size > 0.0 { config.cell_size } else { 1.0 };
        config.cells_x = clamp_cell_axis(config.cells_x);
        config.cells_z = clamp_cell_axis(config.cells_z);
        if config.max_y < config.min_y {
            std::mem::swap(&mut config.min_y, &mut config.max_y);
        }
        Self { config }
    }

    pub fn config(&self) -> &CellGridConfig {
        &self.config
    }
    pub fn cell_size(&self) -> f32 {
        self.config.cell_size
    }
    pub fn cells_x(&self) -> i32 {
        self.config.cells_x
    }
    pub fn cells_z(&self) -> i32 {
        self.config.cells_z
    }
    pub fn cell_count(&self) -> usize {
        self.config.cells_x as usize * self.config.cells_z as usize
    }

    pub fn cell_at(&self, world: Vec3) -> CellCoord {
        let axis = |value: f32, origin: f32| -> i32 {
            if !value.is_finite() || !origin.is_finite() {
                // floor(NaN) is NaN and the int cast is undefined; a
                // non-finite source or grid origin resolves to cell 0
                // instead of arbitrary coordinates.
                return 0;
            }
            let cell = ((value - origin) as f64 / self.config.cell_size as f64).floor();
            if !cell.is_finite() {
                return 0;
            }
            if cell <= i32::MIN as f64 {
                return i32::MIN;
            }
            if cell >= i32::MAX as f64 {
                return i32::MAX;
            }
            cell as i32
        };
        CellCoord {
            x: axis(world.x, self.config.origin_x),
            z: axis(world.z, self.config.origin_z),
        }
    }

    pub fn contains(&self, cell: CellCoord) -> bool {
        cell.x >= 0
            && cell.z >= 0
            && cell.x < self.config.cells_x
            && cell.z < self.config.cells_z
    }

    pub fn cell_origin(&self, cell: CellCoord) -> Vec3 {
        Vec3::new(
            self.config.origin_x + cell.x as f32 * self.config.cell_size,
            self.config.min_y,
            self.config.origin_z + cell.z as f32 * self.config.cell_size,
        )
    }

    pub fn cell_center(&self, cell: CellCoord) -> Vec3 {
        Vec3::new(
            self.config.origin_x + (cell.x as f32 + 0.5) * self.config.cell_size,
            (self.config.min_y + self.config.max_y) * 0.5,
            self.config.origin_z + (cell.z as f32 + 0.5) * self.config.cell_size,
        )
    }

    pub fn cell_bounds(&self, cell: CellCoord) -> Aabb {
        let origin = self.cell_origin(cell);
        Aabb {
            min: origin,
            max: Vec3::new(
                origin.x + self.config.cell_size,
                self.config.max_y,
                origin.z + self.config.cell_size,
            ),
        }
    }

    pub fn chebyshev_distance(&self, a: CellCoord, b: CellCoord) -> i32 {
        let dx = (a.x as i64 - b.x as i64).abs();
        let dz = (a.z as i64 - b.z as i64).abs();
        let distance = dx.max(dz);
        if distance > i32::MAX as i64 {
            i32::MAX
        } else {
            distance as i32
        }
    }

    /// In-bounds cells within Chebyshev `radius` (radius 0 is the centre
    /// cell), ordered by x then z so callers that do not re-sort stay
    /// deterministic.
    pub fn cells_in_radius(&self, center: CellCoord, radius: i32) -> Vec<CellCoord> {
        let mut cells = Vec::new();
        if radius < 0 {
            return cells;
        }
        let min_x = (center.x as i64 - radius as i64).max(0);
        let max_x = (center.x as i64 + radius as i64).min(self.config.cells_x as i64 - 1);
        let min_z = (center.z as i64 - radius as i64).max(0);
        let max_z = (center.z as i64 + radius as i64).min(self.config.cells_z as i64 - 1);
        for x in min_x..=max_x {
            for z in min_z..=max_z {
                cells.push(CellCoord {
                    x: x as i32,
                    z: z as i32,
                });
            }
        }
        cells
    }
}

// ---------------------------------------------------------------------------
// Cell sources
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum CellReadStatus {
    Ok = 0,
    #[default]
    Missing,
    Error,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct CellReadResult {
    pub status: CellReadStatus,
    pub bytes: Vec<u8>,
    pub error: String,
}
impl CellReadResult {
    pub fn ok(bytes: Vec<u8>) -> Self {
        Self {
            status: CellReadStatus::Ok,
            bytes,
            error: String::new(),
        }
    }
    pub fn missing() -> Self {
        Self::default()
    }
    pub fn error(error: String) -> Self {
        Self {
            status: CellReadStatus::Error,
            bytes: Vec::new(),
            error,
        }
    }
}

/// Payload storage for one cell. Implementations must be safe for
/// concurrent `read()` calls from streaming worker threads; `write()`
/// is called from the main thread and must not race an in-flight read.
pub trait CellSource: Send + Sync {
    fn read(&self, cell: CellCoord) -> CellReadResult;
    fn write(&self, cell: CellCoord, bytes: &[u8]) -> Result<(), String>;
    fn name(&self) -> &str {
        "cell-source"
    }
}

/// Test and in-memory-authoring source. Missing means "cell has no
/// data"; an empty payload is a valid, empty cell document.
#[derive(Debug, Default)]
pub struct InMemoryCellSource {
    cells: Mutex<BTreeMap<CellCoord, Vec<u8>>>,
    fail_reads: AtomicBool,
    fail_writes: AtomicBool,
}

impl InMemoryCellSource {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn set_cell(&self, cell: CellCoord, bytes: Vec<u8>) {
        self.cells
            .lock()
            .expect("cell source mutex poisoned")
            .insert(cell, bytes);
    }
    pub fn has_cell(&self, cell: CellCoord) -> bool {
        self.cells
            .lock()
            .expect("cell source mutex poisoned")
            .contains_key(&cell)
    }
    pub fn cell_bytes(&self, cell: CellCoord) -> Vec<u8> {
        self.cells
            .lock()
            .expect("cell source mutex poisoned")
            .get(&cell)
            .cloned()
            .unwrap_or_default()
    }
    pub fn cell_count(&self) -> usize {
        self.cells.lock().expect("cell source mutex poisoned").len()
    }
    pub fn set_fail_reads(&self, fail: bool) {
        self.fail_reads.store(fail, Ordering::Relaxed);
    }
    pub fn set_fail_writes(&self, fail: bool) {
        self.fail_writes.store(fail, Ordering::Relaxed);
    }
}

impl CellSource for InMemoryCellSource {
    fn read(&self, cell: CellCoord) -> CellReadResult {
        if self.fail_reads.load(Ordering::Relaxed) {
            return CellReadResult::error(
                "memory cell source read failure was requested".to_string(),
            );
        }
        let cells = self.cells.lock().expect("cell source mutex poisoned");
        match cells.get(&cell) {
            Some(bytes) => CellReadResult::ok(bytes.clone()),
            None => CellReadResult::missing(),
        }
    }
    fn write(&self, cell: CellCoord, bytes: &[u8]) -> Result<(), String> {
        if self.fail_writes.load(Ordering::Relaxed) {
            return Err("memory cell source write failure was requested".to_string());
        }
        self.cells
            .lock()
            .expect("cell source mutex poisoned")
            .insert(cell, bytes.to_vec());
        Ok(())
    }
    fn name(&self) -> &str {
        "memory"
    }
}

/// Writes `bytes` to `path` atomically: creates parent directories,
/// writes a sibling temp file, flushes it, then renames it into place
/// so a crash never leaves a missing or half-written file.
pub fn write_file_atomic(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("could not create {}: {e}", parent.display()))?;
        }
    }
    let mut tmp_name = path
        .file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| "tmp".to_string());
    tmp_name.push_str(".tmp");
    let tmp_path = path.with_file_name(tmp_name);
    {
        use std::io::Write;
        let mut file = std::fs::File::create(&tmp_path)
            .map_err(|e| format!("could not open {}: {e}", tmp_path.display()))?;
        file.write_all(bytes)
            .map_err(|e| format!("could not write {}: {e}", tmp_path.display()))?;
        file.flush()
            .map_err(|e| format!("could not flush {}: {e}", tmp_path.display()))?;
    }
    std::fs::rename(&tmp_path, path)
        .map_err(|e| format!("could not publish {}: {e}", path.display()))?;
    Ok(())
}

/// Loose-directory source: `<root>/cell_<x>_<z><extension>`. Reads are
/// whole-file; writes replace the file atomically (see
/// [`write_file_atomic`]) so a failed write does not truncate the
/// previous cell state.
pub struct DirectoryCellSource {
    root: PathBuf,
    extension: String,
    mutex: Mutex<()>,
}

impl DirectoryCellSource {
    pub fn new(root: PathBuf, extension: &str) -> Self {
        let mut extension = extension.to_string();
        if !extension.is_empty() && !extension.starts_with('.') {
            extension.insert(0, '.');
        }
        Self {
            root,
            extension,
            mutex: Mutex::new(()),
        }
    }
    pub fn cell_path(&self, cell: CellCoord) -> PathBuf {
        self.root
            .join(format!("cell_{}_{}{}", cell.x, cell.z, self.extension))
    }
    pub fn root(&self) -> &Path {
        &self.root
    }
}

impl CellSource for DirectoryCellSource {
    fn read(&self, cell: CellCoord) -> CellReadResult {
        let _guard = self.mutex.lock().expect("cell source mutex poisoned");
        let path = self.cell_path(cell);
        if !path.exists() {
            return CellReadResult::missing();
        }
        match std::fs::read(&path) {
            Ok(bytes) => CellReadResult::ok(bytes),
            Err(_) => CellReadResult::error(format!("could not open cell file {}", path.display())),
        }
    }
    fn write(&self, cell: CellCoord, bytes: &[u8]) -> Result<(), String> {
        let _guard = self.mutex.lock().expect("cell source mutex poisoned");
        write_file_atomic(&self.cell_path(cell), bytes)
    }
    fn name(&self) -> &str {
        "directory"
    }
}

// ---------------------------------------------------------------------------
// HLOD handoff
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum CellStreamState {
    #[default]
    Unloaded = 0,
    Loading,
    Loaded,
    Failed,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum CellRepresentation {
    #[default]
    None = 0,
    Proxy,
    Full,
}

/// Per-cell level of detail chosen deterministically from the cell
/// centre's distance to the nearest streaming focus. A non-resident
/// cell never reports Full; inside the coarse distance it falls back to
/// Coarse so a missing/deferred fine cell still draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum CellLod {
    #[default]
    None = 0,
    Group,
    Coarse,
    Full,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HlodHandoffConfig {
    pub enabled: bool,
    /// Seconds for proxy geometry to fade in when a cell unloads and out
    /// when the full cell finishes loading.
    pub fade_in_seconds: f32,
    pub fade_out_seconds: f32,
}
impl Default for HlodHandoffConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            fade_in_seconds: 0.35,
            fade_out_seconds: 0.25,
        }
    }
}

fn non_negative(value: f32) -> f32 {
    if value < 0.0 {
        0.0
    } else {
        value
    }
}

/// Per-cell proxy/full representation with a deterministic fade. This
/// is the handoff state the HLOD renderer consumes; it never creates
/// geometry.
#[derive(Clone, Debug)]
pub struct HlodHandoff {
    entries: BTreeMap<CellCoord, HandoffEntry>,
    config: HlodHandoffConfig,
}

#[derive(Clone, Copy, Debug)]
struct HandoffEntry {
    full: bool,
    proxy_alpha: f32,
}

impl Default for HlodHandoff {
    fn default() -> Self {
        Self::new(HlodHandoffConfig::default())
    }
}

impl HlodHandoff {
    pub fn new(mut config: HlodHandoffConfig) -> Self {
        config.fade_in_seconds = non_negative(config.fade_in_seconds);
        config.fade_out_seconds = non_negative(config.fade_out_seconds);
        Self {
            entries: BTreeMap::new(),
            config,
        }
    }

    pub fn set_full(&mut self, cell: CellCoord, full: bool) {
        let entry = self.entries.entry(cell).or_insert(HandoffEntry {
            full,
            proxy_alpha: if full { 0.0 } else { 1.0 },
        });
        entry.full = full;
    }
    pub fn set_none(&mut self, cell: CellCoord) {
        self.entries.remove(&cell);
    }
    pub fn update(&mut self, dt: f32) {
        if dt <= 0.0 {
            return;
        }
        for entry in self.entries.values_mut() {
            let target = if entry.full { 0.0 } else { 1.0 };
            let duration = if entry.full {
                self.config.fade_out_seconds
            } else {
                self.config.fade_in_seconds
            };
            if entry.proxy_alpha == target {
                continue;
            }
            if duration <= 0.0 {
                entry.proxy_alpha = target;
                continue;
            }
            let step = dt / duration;
            if entry.proxy_alpha < target {
                entry.proxy_alpha = target.min(entry.proxy_alpha + step);
            } else {
                entry.proxy_alpha = target.max(entry.proxy_alpha - step);
            }
        }
    }
    pub fn clear(&mut self) {
        self.entries.clear();
    }
    pub fn proxy_alpha(&self, cell: CellCoord) -> f32 {
        self.entries.get(&cell).map(|e| e.proxy_alpha).unwrap_or(0.0)
    }
    pub fn full_alpha(&self, cell: CellCoord) -> f32 {
        match self.entries.get(&cell) {
            Some(entry) if entry.full => 1.0,
            _ => 0.0,
        }
    }
    pub fn representation(&self, cell: CellCoord) -> CellRepresentation {
        match self.entries.get(&cell) {
            None => CellRepresentation::None,
            Some(entry) if entry.full => CellRepresentation::Full,
            Some(entry) if entry.proxy_alpha > 0.0 => CellRepresentation::Proxy,
            Some(_) => CellRepresentation::None,
        }
    }
    pub fn proxy_count(&self) -> usize {
        // A loaded cell whose proxy is still fading out is represented
        // by its detail geometry, not by a proxy; counting it would
        // overstate the streamed census after every reload.
        self.entries
            .values()
            .filter(|entry| !entry.full && entry.proxy_alpha > 0.0)
            .count()
    }
    pub fn tracked_count(&self) -> usize {
        self.entries.len()
    }
    pub fn config(&self) -> &HlodHandoffConfig {
        &self.config
    }
}

// ---------------------------------------------------------------------------
// Streaming configuration, stats, census
// ---------------------------------------------------------------------------

/// One planned GPU upload for a committed cell: a policy key + payload
/// estimate. The asset layer executes the plan and reports completion.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct UploadPlanItem {
    pub key: u64,
    pub bytes: usize,
    pub priority: i32,
    pub generation: u64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct UploadRequest {
    pub key: u64,
    pub bytes: usize,
    pub priority: i32,
    pub generation: u64,
}

/// Backend-agnostic policy for "which GPU uploads may start this frame"
/// (the core UploadScheduler semantics, local to this module): submit
/// deduplicates by key (strictly older generations are dropped; equal
/// or newer replace payload/priority keeping FIFO sequence), plan()
/// orders by priority descending then FIFO ascending and stops at
/// max_items or when the next upload would exceed the byte budget
/// (oversized items are skipped while anything else fits; if nothing
/// fits, the top item is emitted once so progress is guaranteed).
#[derive(Debug)]
pub struct UploadQueue {
    pending: BTreeMap<u64, UploadEntry>,
    byte_budget: usize,
    max_items: u32,
    next_sequence: u64,
    submitted: u64,
    superseded: u64,
    completed: u64,
    planned: u64,
    planned_bytes: u64,
    deferred_bytes: usize,
    last_plan_items: u32,
    accepted_completions: u64,
    stale_completions: u64,
}

#[derive(Clone, Copy, Debug)]
struct UploadEntry {
    request: UploadRequest,
    sequence: u64,
}

/// Process-wide opt-in guard for generation-aware completion. Default
/// OFF so existing hosts keep calling the legacy complete(key) path.
static GENERATION_COMPLETION_ENABLED: AtomicBool = AtomicBool::new(false);

pub fn set_generation_completion_enabled(enabled: bool) {
    GENERATION_COMPLETION_ENABLED.store(enabled, Ordering::Relaxed);
}
pub fn generation_completion_enabled() -> bool {
    GENERATION_COMPLETION_ENABLED.load(Ordering::Relaxed)
}

impl Default for UploadQueue {
    fn default() -> Self {
        Self {
            pending: BTreeMap::new(),
            byte_budget: 0,
            max_items: 0,
            next_sequence: 0,
            submitted: 0,
            superseded: 0,
            completed: 0,
            planned: 0,
            planned_bytes: 0,
            deferred_bytes: 0,
            last_plan_items: 0,
            accepted_completions: 0,
            stale_completions: 0,
        }
    }
}

impl UploadQueue {
    pub fn set_byte_budget(&mut self, bytes: usize) {
        self.byte_budget = bytes;
    }
    pub fn set_max_items(&mut self, max_items: u32) {
        self.max_items = max_items;
    }

    pub fn submit(&mut self, request: UploadRequest) {
        self.submitted += 1;
        if let Some(existing) = self.pending.get(&request.key) {
            if existing.request.generation > request.generation {
                return; // strictly older generation: dropped
            }
            let sequence = existing.sequence;
            self.pending.insert(
                request.key,
                UploadEntry {
                    request,
                    sequence,
                },
            );
            self.superseded += 1;
            return;
        }
        let sequence = self.next_sequence;
        self.next_sequence += 1;
        self.pending.insert(
            request.key,
            UploadEntry {
                request,
                sequence,
            },
        );
    }

    pub fn cancel(&mut self, key: u64) {
        self.pending.remove(&key);
    }

    pub fn complete(&mut self, key: u64) {
        if self.pending.remove(&key).is_some() {
            self.completed += 1;
        }
    }

    /// Gate ON: retire only when the pending generation still matches;
    /// otherwise count a stale completion. Gate OFF: legacy complete().
    pub fn complete_with_generation(&mut self, key: u64, generation: u64) {
        if !generation_completion_enabled() {
            self.complete(key);
            return;
        }
        match self.pending.get(&key) {
            Some(entry) if entry.request.generation == generation => {
                self.pending.remove(&key);
                self.accepted_completions += 1;
                self.completed += 1;
            }
            Some(_) => {
                self.stale_completions += 1;
            }
            None => {}
        }
    }

    pub fn clear(&mut self) {
        self.pending.clear();
    }

    pub fn pending_count(&self) -> u32 {
        self.pending.len() as u32
    }

    /// Computes this frame's plan without mutating the queue (items
    /// stay pending until complete()).
    pub fn plan(&mut self) -> Vec<UploadPlanItem> {
        let mut entries: Vec<&UploadEntry> = self.pending.values().collect();
        entries.sort_by(|a, b| {
            b.request
                .priority
                .cmp(&a.request.priority)
                .then_with(|| a.sequence.cmp(&b.sequence))
        });
        let mut out: Vec<UploadPlanItem> = Vec::new();
        let mut used_bytes = 0usize;
        for entry in &entries {
            if (out.len() as u32) >= self.max_items {
                break;
            }
            if used_bytes + entry.request.bytes > self.byte_budget {
                continue; // oversized: skipped while anything else fits
            }
            used_bytes += entry.request.bytes;
            out.push(UploadPlanItem {
                key: entry.request.key,
                bytes: entry.request.bytes,
                priority: entry.request.priority,
                generation: entry.request.generation,
            });
        }
        if out.is_empty() {
            if let Some(first) = entries.first() {
                out.push(UploadPlanItem {
                    key: first.request.key,
                    bytes: first.request.bytes,
                    priority: first.request.priority,
                    generation: first.request.generation,
                });
                used_bytes = first.request.bytes;
            }
        }
        let total_pending_bytes: usize = self.pending.values().map(|e| e.request.bytes).sum();
        self.deferred_bytes = total_pending_bytes.saturating_sub(used_bytes);
        self.planned += out.len() as u64;
        self.planned_bytes += used_bytes as u64;
        self.last_plan_items = out.len() as u32;
        out
    }
}

pub struct StreamingConfig {
    /// When false, request_load performs the source read inline on the
    /// calling thread. Tests and tools use this; the runtime keeps it on.
    pub asynchronous: bool,
    /// Background readers. Clamped to [1, 8]; ignored when asynchronous is off.
    pub worker_count: u32,

    /// Chebyshev cell radii around the viewer.
    pub load_radius: i32,
    /// Hysteresis: must be >= load_radius.
    pub unload_radius: i32,
    /// Proxy representation range.
    pub hlod_radius: i32,

    /// Distance LOD breakpoint, measured from the cell centre to the
    /// nearest streaming focus. A resident cell is always Full (fine).
    /// A non-resident cell inside this distance falls back to the
    /// per-cell proxy; beyond it the 4 x 4 parent group proxy
    /// represents it. Clamped to [0, 1e7]; 0 keeps every represented
    /// non-resident cell on the per-cell proxy tier.
    pub lod_coarse_distance_m: f32,
    /// Missing/deferred fine cells still draw their coarse representation.
    pub lod_fallback_for_missing: bool,

    /// Per-update budgets. Loaded cells outside load_radius are evicted
    /// before new requests are issued. `max_commits_per_update` bounds
    /// how many cells apply per update;
    /// `max_commit_bytes_per_update` bounds the payload bytes admitted
    /// per update. The entity-apply cost is not known before the load,
    /// so it is bounded by the resident memory budget after commit, not
    /// by the byte gate.
    pub max_loaded_cells: u32,
    pub max_in_flight: u32,
    /// When true, a ready cell is committed as soon as its read finishes
    /// instead of waiting for every earlier request. Stale results are
    /// still rejected by generation in commit(), so this cannot apply
    /// an old payload. Off by default: an existing session keeps its
    /// deterministic commit order.
    pub out_of_order_commit: bool,
    pub max_commits_per_update: u32,
    pub max_commit_bytes_per_update: usize,
    /// Caps how many entities streaming may create in one update. Each
    /// created entity eventually uploads GPU resources, so this smooths
    /// upload spikes from cells whose payload byte size is small but
    /// whose actor count is large. 0 disables the gate; the byte and
    /// cell-count budgets still apply.
    pub max_commit_entities_per_update: usize,

    /// Hand each committed cell's upload hint to the upload queue so
    /// the asset layer can drain a bounded per-frame plan. Off by
    /// default: the scheduler is a policy layer and does not perform
    /// GPU calls itself.
    pub upload_scheduling: bool,
    pub upload_byte_budget: usize,
    pub upload_max_items: u32,
    /// Optional renderer/asset bridge. Called once per planned upload;
    /// returning true retires the request, false leaves it pending for
    /// the next update.
    pub upload_sink: Option<Box<dyn FnMut(&UploadPlanItem) -> bool + Send>>,

    /// Estimated resident bytes = payload bytes + entity_count *
    /// entity_memory_estimate.
    pub memory_budget_bytes: usize,
    pub entity_memory_estimate: usize,
    pub unknown_cell_estimate_bytes: usize,

    /// Dirty cells are written back before their entities are destroyed.
    pub save_on_unload: bool,
    /// When false, every unload writes the cell even if it was not
    /// marked dirty.
    pub save_dirty_only: bool,
    /// A failed save keeps the cell resident instead of silently
    /// discarding it.
    pub abort_unload_on_save_failure: bool,
    /// Write budget for unloads triggered by update(). The write
    /// happens on the main thread so the cell file is durable before
    /// its entities are destroyed; these two limits cap that stall. A
    /// cell whose save is due but would exceed the budget stays
    /// resident and is retried next update
    /// (StreamingStats::save_deferrals). Explicit unload_cell() /
    /// save_cell() calls ignore the budget because the caller owns the stall.
    pub max_saves_per_update: u32,
    pub max_save_bytes_per_update: usize,

    pub hlod: HlodHandoffConfig,
}

impl Default for StreamingConfig {
    fn default() -> Self {
        Self {
            asynchronous: true,
            worker_count: 1,
            load_radius: 2,
            unload_radius: 3,
            hlod_radius: 4,
            lod_coarse_distance_m: 1280.0,
            lod_fallback_for_missing: true,
            max_loaded_cells: 64,
            max_in_flight: 4,
            out_of_order_commit: false,
            max_commits_per_update: 2,
            max_commit_bytes_per_update: 4 * 1024 * 1024,
            max_commit_entities_per_update: 0,
            upload_scheduling: false,
            upload_byte_budget: 4 * 1024 * 1024,
            upload_max_items: 4,
            upload_sink: None,
            memory_budget_bytes: 512 * 1024 * 1024,
            entity_memory_estimate: 512,
            unknown_cell_estimate_bytes: 64 * 1024,
            save_on_unload: true,
            save_dirty_only: true,
            abort_unload_on_save_failure: true,
            max_saves_per_update: 4,
            max_save_bytes_per_update: 1024 * 1024,
            hlod: HlodHandoffConfig::default(),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct StreamingStats {
    pub loaded_cells: usize,
    pub loading_cells: usize,
    pub proxy_cells: usize,
    pub owned_entities: usize,
    pub pending_requests: usize,
    pub pending_commits: usize,
    pub loaded_bytes: usize,
    pub estimated_bytes: usize,
    pub active_entities: usize,
    pub hidden_by_layer: usize,
    pub always_loaded_cells: usize,
    pub data_layers: usize,
    // Budget-deferred cells (did not fit this update) and the LOD census.
    pub deferred_cells: usize,
    pub hlod_cells: usize,
    pub lod_full_cells: usize,
    pub lod_coarse_cells: usize,
    pub lod_group_cells: usize,
    pub resident_budget_bytes: usize,

    pub cells_loaded: u64,
    pub cells_unloaded: u64,
    pub cells_evicted: u64,
    pub cells_committed: u64,
    pub load_failures: u64,
    pub save_failures: u64,
    // Unloads postponed because the per-update write budget was exhausted.
    pub save_deferrals: u64,
    pub budget_skips: u64,
    // Commits postponed specifically by the per-update entity budget.
    pub entity_budget_deferrals: u64,
    pub budget_rejections: u64,
    pub stale_results: u64,
    pub layer_toggles: u64,

    // Entities visited by the most recent successful cell commit. The
    // additive loader reports created entities, so this equals the
    // cell's entity count and does not scale with unrelated live
    // entities.
    pub last_commit_entities: usize,
    pub total_commit_entities: u64,
    // Upload-budget hint for the committed cell and the whole session.
    pub last_commit_upload_bytes: usize,
    pub total_upload_bytes: u64,
    // Opt-in upload scheduler census (zero when upload_scheduling is off).
    pub uploads_pending: u32,
    pub uploads_planned: u32,
    pub uploads_deferred_bytes: usize,

    // Wall-clock cost of the most recent update() and the worst one
    // since construction. The harness uses this for the no-hitch gate.
    // The commit pair isolates the main-thread apply cost from the
    // streaming scan.
    pub last_update_ms: f32,
    pub max_update_ms: f32,
    pub last_commit_ms: f32,
    pub max_commit_ms: f32,
}

/// One frame's streaming census. `evicted` counts cells unloaded during
/// the last update (range eviction and budget eviction); `pending`
/// counts cells whose read is in flight; `deferred` counts desired
/// cells that did not fit the budget and will be retried. `hlod` counts
/// cells represented only by a coarse proxy. `bytes_resident` is the
/// estimate that is compared against `bytes_budget`; it never exceeds
/// the budget after an update returns (debug/diagnostic dump, not a hot
/// path).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StreamingCensus {
    pub frame: u64,
    pub loaded: usize,
    pub pending: usize,
    pub evicted: usize,
    pub deferred: usize,
    pub failed: usize,
    pub hlod: usize,
    pub lod_full: usize,
    pub lod_coarse: usize,
    pub lod_group: usize,
    pub bytes_resident: usize,
    pub bytes_budget: usize,
    pub bytes_pending_estimate: usize,
    pub last_update_ms: f32,
    pub last_commit_ms: f32,
}

// ---------------------------------------------------------------------------
// WHLS payload helpers (additive apply + filtered save)
// ---------------------------------------------------------------------------

/// Serializes only `keep` entities of `scene` as a WHLS document
/// (the filtered writer: serials remapped to 0..n in hierarchy order,
/// hierarchy pairs and component sections restricted to the kept set).
pub fn save_filtered(scene: &Scene, keep: &[Entity]) -> Vec<u8> {
    let keep_set: HashSet<Entity> = keep.iter().copied().collect();
    let mut ordered: Vec<Entity> = scene
        .hierarchy_order()
        .into_iter()
        .filter(|entity| keep_set.contains(entity))
        .collect();
    // Entities created through the additive apply may not sit in the
    // hierarchy order list; append any kept entity it missed so the
    // filtered document never drops an owned actor.
    {
        let seen: HashSet<Entity> = ordered.iter().copied().collect();
        for &entity in keep {
            if !seen.contains(&entity) {
                ordered.push(entity);
            }
        }
    }
    let serial: HashMap<Entity, u32> = ordered
        .iter()
        .enumerate()
        .map(|(index, &entity)| (entity, index as u32))
        .collect();
    let entity_count = ordered.len() as u32;

    let mut writer = BinaryWriter::new();
    writer.write_bytes(&K_SCENE_MAGIC);
    writer.write_u32(K_SCENE_FORMAT_VERSION);
    let entity_count_offset = writer.size();
    writer.write_u32(0);
    let section_count_offset = writer.size();
    writer.write_u32(0);
    for index in 0..entity_count {
        writer.write_u32(index);
    }
    let mut parent_pairs: Vec<(u32, u32)> = Vec::new();
    for &entity in &ordered {
        let parent = scene.parent_of(entity);
        if parent != K_INVALID_ENTITY {
            if let (Some(child), Some(parent)) =
                (serial.get(&entity), serial.get(&parent))
            {
                parent_pairs.push((*child, *parent));
            }
        }
    }
    parent_pairs.sort();
    writer.write_u32(parent_pairs.len() as u32);
    for (child, parent) in &parent_pairs {
        writer.write_u32(*child);
        writer.write_u32(*parent);
    }
    let to_serial = |entity: Entity| -> u32 {
        serial.get(&entity).copied().unwrap_or(K_INVALID_SERIAL_ENTITY)
    };
    let mut section_count = 0u32;
    for info_idx in scene.components.sorted_indices() {
        let info = scene.components.info(info_idx).clone();
        let mut records: Vec<(u32, Entity)> = Vec::new();
        for entity in scene.pool_entities(info_idx) {
            if let Some(serial_id) = serial.get(&entity) {
                records.push((*serial_id, entity));
            }
        }
        if records.is_empty() {
            continue;
        }
        records.sort();
        writer.write_u32(info.name.len() as u32);
        writer.write_bytes(info.name.as_bytes());
        writer.write_u32(info.version);
        writer.write_u32(records.len() as u32);
        for (serial_id, entity) in &records {
            let mut payload = BinaryWriter::new();
            if let (Some(save), Some(value)) = (info.save, scene.value(info_idx, *entity)) {
                save(value, &mut payload, &to_serial);
            }
            writer.write_u32(*serial_id);
            writer.write_u32(payload.size() as u32);
            writer.write_bytes(payload.data());
        }
        section_count += 1;
    }
    writer.patch_u32(entity_count_offset, entity_count);
    writer.patch_u32(section_count_offset, section_count);
    writer.into_data()
}

/// Applies a WHLS document additively to `scene`, returning the
/// entities it created. On failure every partially created entity is
/// destroyed and `None` is returned, so a rejected cell never leaves a
/// partial actor set in the scene.
fn apply_additive(scene: &mut Scene, bytes: &[u8]) -> Option<Vec<Entity>> {
    let doc = parse_document(bytes)?;
    let before: HashSet<Entity> = scene.entities().into_iter().collect();
    if !build_into(scene, &doc) {
        for entity in scene.entities() {
            if !before.contains(&entity) && scene.valid(entity) {
                scene.destroy(entity);
            }
        }
        return None;
    }
    let created: Vec<Entity> = scene
        .entities()
        .into_iter()
        .filter(|entity| !before.contains(entity))
        .collect();
    Some(created)
}

/// Entity count of a WHLS document without building it (the worker's
/// prepare step). Zero when the bytes are not a valid document header.
fn document_entity_count(bytes: &[u8]) -> u32 {
    if bytes.len() < 16 || &bytes[0..4] != &K_SCENE_MAGIC[..] {
        return 0;
    }
    let version = u32::from_le_bytes(bytes[4..8].try_into().expect("4 bytes"));
    if version != K_SCENE_FORMAT_VERSION {
        return 0;
    }
    u32::from_le_bytes(bytes[8..12].try_into().expect("4 bytes"))
}

// ---------------------------------------------------------------------------
// Mosaic streaming service
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
struct CellRuntime {
    state: CellStreamState,
    pub generation: u64,
    pending_sequence: u64,
    has_pending_sequence: bool,
    payload_bytes: usize,
    entity_count: usize,
    size_hint_bytes: usize,
    /// Frame of the last residency touch (load or desired-set membership).
    last_touch_frame: u64,
    lod: CellLod,
    dirty: bool,
    budget_blocked: bool,
}
impl Default for CellRuntime {
    fn default() -> Self {
        Self {
            state: CellStreamState::Unloaded,
            generation: 0,
            pending_sequence: 0,
            has_pending_sequence: false,
            payload_bytes: 0,
            entity_count: 0,
            size_hint_bytes: 0,
            last_touch_frame: 0,
            lod: CellLod::None,
            dirty: false,
            budget_blocked: false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct PendingRequest {
    cell: CellCoord,
    pub generation: u64,
    sequence: u64,
}

#[derive(Clone, Debug)]
struct PendingResult {
    cell: CellCoord,
    pub generation: u64,
    sequence: u64,
    /// Monotonic completion stamp, assigned when the worker finishes.
    /// Used only by out-of-order commit so ready cells apply in
    /// completion order.
    completion: u64,
    /// Entity count prepared on the worker by parsing the document
    /// header there; lets the main thread budget uploads before
    /// applying the cell.
    entity_count: u32,
    /// Payload bytes + entity_count * the configured per-entity
    /// estimate. An upper-bound hint for the GPU upload layer,
    /// computed off-thread.
    upload_bytes_estimate: usize,
    status: CellReadStatus,
    bytes: Vec<u8>,
    error: String,
}

#[derive(Default)]
struct QueueState {
    requests: VecDeque<PendingRequest>,
    completed: BTreeMap<u64, PendingResult>,
    stopping: bool,
    in_flight: u32,
}

struct QueueShared {
    state: Mutex<QueueState>,
    work_cv: Condvar,
    done_cv: Condvar,
    next_completion: AtomicU64,
}

impl QueueShared {
    fn new() -> Self {
        Self {
            state: Mutex::new(QueueState::default()),
            work_cv: Condvar::new(),
            done_cv: Condvar::new(),
            next_completion: AtomicU64::new(0),
        }
    }
    fn in_flight(&self) -> u32 {
        self.state.lock().expect("queue mutex poisoned").in_flight
    }
}

fn worker_loop(
    shared: Arc<QueueShared>,
    source: Arc<dyn CellSource>,
    entity_memory_estimate: usize,
) {
    loop {
        let request = {
            let mut state = shared.state.lock().expect("queue mutex poisoned");
            loop {
                if !state.requests.is_empty() {
                    break;
                }
                if state.stopping {
                    return;
                }
                state = shared
                    .work_cv
                    .wait(state)
                    .expect("queue mutex poisoned");
            }
            state.requests.pop_front().expect("non-empty checked")
        };

        let read = source.read(request.cell);

        let mut state = shared.state.lock().expect("queue mutex poisoned");
        let mut entity_count = 0u32;
        if read.status == CellReadStatus::Ok && !read.bytes.is_empty() {
            entity_count = document_entity_count(&read.bytes);
        }
        let upload_bytes_estimate =
            read.bytes.len() + entity_count as usize * entity_memory_estimate;
        let result = PendingResult {
            cell: request.cell,
            generation: request.generation,
            sequence: request.sequence,
            completion: shared.next_completion.fetch_add(1, Ordering::Relaxed),
            entity_count,
            upload_bytes_estimate,
            status: read.status,
            bytes: read.bytes,
            error: read.error,
        };
        // Keyed by request sequence so completion order never depends on
        // which worker happened to finish first.
        state.completed.insert(request.sequence, result);
        state.in_flight = state.in_flight.saturating_sub(1);
        drop(state);
        shared.done_cv.notify_all();
    }
}

/// Streams a scene from a cell grid.
///
/// Threading contract: the source is read on worker threads; everything
/// else (scene mutation, cell state, ownership, HLOD) happens on the
/// calling thread. `update` is therefore the only place a loaded cell
/// touches the scene, and `flush` is the blocking equivalent for tests
/// and load screens.
///
/// The borrowed scene of the C++ lane is explicit here: every operation
/// that touches the scene takes it as a parameter, and `stats`/
/// `census` accept the scene optionally for the hidden/active census.
pub struct Mosaic {
    grid: CellGrid,
    source: Arc<dyn CellSource>,
    config: StreamingConfig,
    hlod: HlodHandoff,
    uploads: UploadQueue,
    asset: Option<Arc<Mutex<WorldAsset>>>,
    // Runtime data-layer state. Definitions come from the world asset;
    // the maps keep per-session toggles even when no asset is attached.
    layer_active: BTreeMap<String, bool>,
    layer_visible: BTreeMap<String, bool>,
    layer_policy: BTreeMap<String, u8>,
    entity_layers: HashMap<Entity, Vec<String>>,
    always_loaded_cells: Vec<CellCoord>,

    cells: BTreeMap<CellCoord, CellRuntime>,
    owned: BTreeMap<CellCoord, Vec<Entity>>,
    owner_by_entity: HashMap<Entity, CellCoord>,

    loaded_bytes: usize,
    estimated_bytes: usize,

    // Reset at the start of every update(); charged by unload_cell_impl().
    update_saves: u32,
    update_save_bytes: usize,

    counters: StreamingStats,
    frame: u64,
    last_evicted: usize,
    last_commit_batch: Vec<CellCoord>,

    // Worker plumbing. Request sequences are assigned on the main
    // thread in enqueue order. Workers place completed reads into the
    // completed map keyed by sequence; drain_results moves them into a
    // sequence-sorted deferred queue so commit order is independent of
    // worker scheduling.
    queue: Arc<QueueShared>,
    workers: Vec<std::thread::JoinHandle<()>>,
    deferred: Vec<PendingResult>,

    // Main-thread sequence bookkeeping. A canceled queued request
    // retires its sequence so it cannot block later commits. An
    // in-flight canceled read still completes, then its stale result
    // is dropped and the sequence is retired at drain time.
    next_request_sequence: u64,
    next_commit_sequence: u64,
    retired_sequences: HashSet<u64>,
}

impl Mosaic {
    pub fn new(grid: CellGrid, source: Arc<dyn CellSource + 'static>, config: StreamingConfig) -> Self {
        Self::with_asset(grid, source, config, None)
    }

    /// World-asset constructor: the asset supplies the actor table,
    /// data-layer definitions, and the spatial index used to filter
    /// cells and layer membership. The partition never owns the asset
    /// exclusively — it is shared behind a mutex with the actor-file
    /// source that may read it on worker threads.
    pub fn with_asset(
        grid: CellGrid,
        source: Arc<dyn CellSource + 'static>,
        mut config: StreamingConfig,
        asset: Option<Arc<Mutex<WorldAsset>>>,
    ) -> Self {
        let mut hlod = HlodHandoff::new(config.hlod);
        let max_radius = grid.cells_x().max(grid.cells_z());
        config.load_radius = columns_clamp_radius(config.load_radius, 0, max_radius);
        config.unload_radius = columns_clamp_radius(config.unload_radius, config.load_radius, max_radius);
        config.hlod_radius = columns_clamp_radius(config.hlod_radius, config.unload_radius, max_radius);
        config.worker_count = config.worker_count.clamp(1, 8);
        config.max_loaded_cells = config.max_loaded_cells.max(1);
        config.max_in_flight = config.max_in_flight.max(1);
        config.max_commits_per_update = config.max_commits_per_update.max(1);
        config.max_commit_bytes_per_update = config.max_commit_bytes_per_update.max(1);
        config.entity_memory_estimate = config.entity_memory_estimate.max(1);
        config.unknown_cell_estimate_bytes = config.unknown_cell_estimate_bytes.max(1);
        config.max_saves_per_update = config.max_saves_per_update.max(1);
        config.max_save_bytes_per_update = config.max_save_bytes_per_update.max(1);
        config.lod_coarse_distance_m = config.lod_coarse_distance_m.clamp(0.0, 1.0e7);
        config.hlod = *hlod.config();

        let mut uploads = UploadQueue::default();
        uploads.set_byte_budget(config.upload_byte_budget);
        uploads.set_max_items(config.upload_max_items);

        let queue = Arc::new(QueueShared::new());
        let mut mosaic = Self {
            grid,
            source,
            config,
            hlod: std::mem::take(&mut hlod),
            uploads,
            asset,
            layer_active: BTreeMap::new(),
            layer_visible: BTreeMap::new(),
            layer_policy: BTreeMap::new(),
            entity_layers: HashMap::new(),
            always_loaded_cells: Vec::new(),
            cells: BTreeMap::new(),
            owned: BTreeMap::new(),
            owner_by_entity: HashMap::new(),
            loaded_bytes: 0,
            estimated_bytes: 0,
            update_saves: 0,
            update_save_bytes: 0,
            counters: StreamingStats::default(),
            frame: 0,
            last_evicted: 0,
            last_commit_batch: Vec::new(),
            queue: queue.clone(),
            workers: Vec::new(),
            deferred: Vec::new(),
            next_request_sequence: 0,
            next_commit_sequence: 0,
            retired_sequences: HashSet::new(),
        };
        mosaic.initialize_layer_state();
        if mosaic.config.asynchronous {
            mosaic.start_workers();
        }
        mosaic
    }

    pub fn grid(&self) -> &CellGrid {
        &self.grid
    }
    pub fn config(&self) -> &StreamingConfig {
        &self.config
    }
    pub fn source(&self) -> &dyn CellSource {
        &*self.source
    }
    pub fn hlod(&self) -> &HlodHandoff {
        &self.hlod
    }
    pub fn hlod_mut(&mut self) -> &mut HlodHandoff {
        &mut self.hlod
    }
    /// The upload queue (bounded plan for committed cells). The caller
    /// drains plans on the main thread, performs the real GPU uploads,
    /// then completes items. Empty when upload_scheduling is off.
    pub fn uploads(&mut self) -> &mut UploadQueue {
        &mut self.uploads
    }

    fn start_workers(&mut self) {
        for _ in 0..self.config.worker_count {
            let queue = self.queue.clone();
            let source = self.source.clone();
            let estimate = self.config.entity_memory_estimate;
            self.workers.push(std::thread::spawn(move || {
                worker_loop(queue, source, estimate);
            }));
        }
    }

    fn stop_workers(&mut self) {
        {
            let mut state = self.queue.state.lock().expect("queue mutex poisoned");
            if state.stopping {
                return;
            }
            state.stopping = true;
            let queued = state.requests.len() as u32;
            state.in_flight = state.in_flight.saturating_sub(queued);
            state.requests.clear();
        }
        self.queue.work_cv.notify_all();
        for worker in self.workers.drain(..) {
            let _ = worker.join();
        }
    }

    fn enqueue(&mut self, cell: CellCoord, sequence: u64, error: &mut String) -> bool {
        let generation = self.runtime(cell).generation;
        {
            let mut state = self.queue.state.lock().expect("queue mutex poisoned");
            if state.in_flight >= self.config.max_in_flight {
                *error = "streaming source is at its in-flight budget".to_string();
                return false;
            }
            state.requests.push_back(PendingRequest {
                cell,
                generation,
                sequence,
            });
            state.in_flight += 1;
        }
        self.queue.work_cv.notify_one();
        true
    }

    fn runtime(&mut self, cell: CellCoord) -> &mut CellRuntime {
        self.cells.entry(cell).or_default()
    }

    pub fn state(&self, cell: CellCoord) -> CellStreamState {
        self.cells.get(&cell).map(|e| e.state).unwrap_or_default()
    }
    pub fn is_loaded(&self, cell: CellCoord) -> bool {
        self.state(cell) == CellStreamState::Loaded
    }
    pub fn is_dirty(&self, cell: CellCoord) -> bool {
        self.cells.get(&cell).map(|e| e.dirty).unwrap_or(false)
    }
    pub fn owned_entities(&self, cell: CellCoord) -> &[Entity] {
        match self.owned.get(&cell) {
            Some(entities) => entities,
            None => &[],
        }
    }

    /// Explicit ownership for entities authored outside the streaming
    /// source. Reassigning marks both old and new cells dirty.
    pub fn assign_entity(&mut self, entity: Entity, cell: CellCoord) {
        if entity == K_INVALID_ENTITY || !self.grid.contains(cell) {
            return;
        }
        if let Some(&previous) = self.owner_by_entity.get(&entity) {
            if previous == cell {
                return;
            }
            if let Some(entities) = self.owned.get_mut(&previous) {
                entities.retain(|&e| e != entity);
            }
            let previous_state = self.runtime(previous);
            previous_state.dirty = true;
            if previous_state.entity_count > 0 {
                previous_state.entity_count -= 1;
            }
            self.estimated_bytes = self
                .estimated_bytes
                .saturating_sub(self.config.entity_memory_estimate);
        }
        self.owner_by_entity.insert(entity, cell);
        self.owned.entry(cell).or_default().push(entity);
        let assigned = self.runtime(cell);
        assigned.entity_count += 1;
        assigned.dirty = true;
        self.estimated_bytes += self.config.entity_memory_estimate;
    }

    pub fn release_entity(&mut self, entity: Entity) -> bool {
        let Some(cell) = self.owner_by_entity.remove(&entity) else {
            return false;
        };
        if let Some(entities) = self.owned.get_mut(&cell) {
            entities.retain(|&e| e != entity);
            if entities.is_empty() {
                self.owned.remove(&cell);
            }
        }
        let released = self.runtime(cell);
        released.dirty = true;
        if released.entity_count > 0 {
            released.entity_count -= 1;
        }
        self.estimated_bytes = self
            .estimated_bytes
            .saturating_sub(self.config.entity_memory_estimate);
        true
    }

    pub fn try_cell_for_entity(&self, entity: Entity) -> Option<CellCoord> {
        self.owner_by_entity.get(&entity).copied()
    }

    /// Marks a resident cell for write-back. Runtime edits call this;
    /// streamed loads start clean, and a successful save clears it.
    pub fn mark_dirty(&mut self, cell: CellCoord) {
        self.runtime(cell).dirty = true;
    }
    pub fn mark_all_dirty(&mut self) {
        for entry in self.cells.values_mut() {
            if entry.state == CellStreamState::Loaded {
                entry.dirty = true;
            }
        }
    }

    /// Explicit single-cell load. Returns false for an out-of-bounds
    /// cell or when `max_in_flight` is full.
    pub fn request_load(&mut self, cell: CellCoord, error: &mut String) -> bool {
        if !self.grid.contains(cell) {
            *error = "cell is outside the grid".to_string();
            return false;
        }

        let state = self.runtime(cell).state;
        if state == CellStreamState::Loaded || state == CellStreamState::Loading {
            return true;
        }
        // Explicit requests share the same hard cap as update()-driven
        // admission; otherwise a caller can load unbounded cells one
        // request at a time.
        let active_cells = self
            .cells
            .values()
            .filter(|entry| {
                entry.state == CellStreamState::Loaded || entry.state == CellStreamState::Loading
            })
            .count() as u64;
        if self.config.max_loaded_cells > 0 && active_cells >= u64::from(self.config.max_loaded_cells) {
            *error = "the loaded-cell cap is reached".to_string();
            return false;
        }

        let generation = {
            let entry = self.runtime(cell);
            entry.state = CellStreamState::Loading;
            entry.generation += 1;
            entry.budget_blocked = false;
            entry.generation
        };
        let _ = generation;

        if self.config.asynchronous {
            let sequence = self.next_request_sequence;
            if !self.enqueue(cell, sequence, error) {
                self.runtime(cell).state = CellStreamState::Unloaded;
                return false;
            }
            self.next_request_sequence += 1;
            let entry = self.runtime(cell);
            entry.pending_sequence = sequence;
            entry.has_pending_sequence = true;
            return true;
        }

        let read = self.source.read(cell);
        let mut entity_count = 0u32;
        if read.status == CellReadStatus::Ok && !read.bytes.is_empty() {
            entity_count = document_entity_count(&read.bytes);
        }
        let upload_bytes_estimate =
            read.bytes.len() + entity_count as usize * self.config.entity_memory_estimate;
        let sequence = self.next_request_sequence;
        self.next_request_sequence += 1;
        let completion = self.queue.next_completion.fetch_add(1, Ordering::Relaxed);
        let result = PendingResult {
            cell,
            generation: self.runtime(cell).generation,
            sequence,
            completion,
            entity_count,
            upload_bytes_estimate,
            status: read.status,
            bytes: read.bytes,
            error: read.error,
        };
        {
            let mut state = self.queue.state.lock().expect("queue mutex poisoned");
            state.completed.insert(sequence, result);
        }
        self.queue.done_cv.notify_all();
        true
    }

    pub fn cancel_load(&mut self, cell: CellCoord) {
        let Some(entry) = self.cells.get_mut(&cell) else {
            return;
        };
        if entry.state != CellStreamState::Loading {
            return;
        }
        entry.state = CellStreamState::Unloaded;
        entry.generation += 1;
        if !entry.has_pending_sequence {
            return;
        }
        let sequence = entry.pending_sequence;
        {
            let mut state = self.queue.state.lock().expect("queue mutex poisoned");
            if let Some(at) = state
                .requests
                .iter()
                .position(|candidate| candidate.sequence == sequence)
            {
                state.requests.remove(at);
                state.in_flight = state.in_flight.saturating_sub(1);
            }
        }
        self.retire_sequence(sequence);
        let entry = self.runtime(cell);
        entry.has_pending_sequence = false;
    }

    fn retire_sequence(&mut self, sequence: u64) {
        self.retired_sequences.insert(sequence);
        self.advance_commit_sequence();
    }

    fn advance_commit_sequence(&mut self) {
        while self.retired_sequences.remove(&self.next_commit_sequence) {
            self.next_commit_sequence += 1;
        }
    }

    fn save_cell_impl(
        &mut self,
        scene: &Scene,
        cell: CellCoord,
        error: &mut String,
        bytes_written: Option<&mut usize>,
    ) -> bool {
        let owned: Vec<Entity> = self.owned.get(&cell).cloned().unwrap_or_default();
        let payload = save_filtered(scene, &owned);
        match self.source.write(cell, &payload) {
            Ok(()) => {
                if let Some(slot) = bytes_written {
                    *slot = payload.len();
                }
                self.runtime(cell).dirty = false;
                true
            }
            Err(write_error) => {
                self.counters.save_failures += 1;
                *error = if write_error.is_empty() {
                    "cell source rejected the write".to_string()
                } else {
                    write_error
                };
                false
            }
        }
    }

    /// Writes the cell's owned entities (an untouched cell writes a
    /// valid empty document).
    pub fn save_cell(&mut self, scene: &Scene, cell: CellCoord, error: &mut String) -> bool {
        self.save_cell_impl(scene, cell, error, None)
    }

    pub fn save_dirty_cells(&mut self, scene: &Scene, error: &mut String) -> bool {
        let mut dirty: Vec<CellCoord> = self
            .cells
            .iter()
            .filter(|(cell, entry)| {
                entry.dirty
                    && (entry.state == CellStreamState::Loaded
                        || !self.owned_entities(**cell).is_empty())
            })
            .map(|(cell, _)| *cell)
            .collect();
        dirty.sort();
        let mut all_saved = true;
        for cell in dirty {
            let mut cell_error = String::new();
            if !self.save_cell(scene, cell, &mut cell_error) {
                if all_saved {
                    *error = cell_error;
                }
                all_saved = false;
            }
        }
        all_saved
    }

    fn unload_cell_impl(
        &mut self,
        scene: &mut Scene,
        cell: CellCoord,
        save: bool,
        budgeted: bool,
    ) -> bool {
        if !self.cells.contains_key(&cell) {
            return true;
        }
        if self.state(cell) == CellStreamState::Loading {
            self.cancel_load(cell);
        }

        let (entry_state, payload_bytes, entity_count, dirty) = {
            let entry = self.runtime(cell);
            (
                entry.state,
                entry.payload_bytes,
                entry.entity_count,
                entry.dirty,
            )
        };
        let has_assigned = !self.owned_entities(cell).is_empty();
        let needs_save = (entry_state == CellStreamState::Loaded || has_assigned)
            && save
            && self.config.save_on_unload
            && (!self.config.save_dirty_only || dirty);
        if needs_save {
            if budgeted {
                // The serialized size is not known until save runs, so
                // charge the last payload size as the estimate. A dirty
                // cell that was never saved falls back to the
                // unknown-cell reservation.
                let estimate = if payload_bytes > 0 {
                    payload_bytes
                } else {
                    self.config.unknown_cell_estimate_bytes
                };
                let count_full = self.update_saves >= self.config.max_saves_per_update;
                let bytes_full = self.update_save_bytes > 0
                    && self.update_save_bytes + estimate > self.config.max_save_bytes_per_update;
                if count_full || bytes_full {
                    // Keep the cell resident so its edits are not lost;
                    // the next update retries the write once the budget
                    // has room.
                    self.counters.save_deferrals += 1;
                    return false;
                }
            }
            let mut save_error = String::new();
            let mut written = 0usize;
            if !self.save_cell_impl(scene, cell, &mut save_error, Some(&mut written)) {
                if self.config.abort_unload_on_save_failure {
                    return false;
                }
            } else if budgeted {
                self.update_saves += 1;
                self.update_save_bytes += written;
            }
        }

        if let Some(entities) = self.owned.remove(&cell) {
            for entity in &entities {
                self.owner_by_entity.remove(entity);
                self.entity_layers.remove(entity);
                if scene.valid(*entity) {
                    scene.destroy(*entity);
                }
            }
        }

        if entry_state == CellStreamState::Loaded {
            self.loaded_bytes = self.loaded_bytes.saturating_sub(payload_bytes);
            self.estimated_bytes = self.estimated_bytes.saturating_sub(
                payload_bytes + entity_count * self.config.entity_memory_estimate,
            );
            self.counters.cells_unloaded += 1;
        }

        let was_resident = entry_state == CellStreamState::Loaded
            || entry_state == CellStreamState::Loading;
        {
            let entry = self.runtime(cell);
            entry.state = CellStreamState::Unloaded;
            entry.payload_bytes = 0;
            entry.entity_count = 0;
            entry.dirty = false;
            entry.budget_blocked = false;
            entry.has_pending_sequence = false;
            entry.lod = CellLod::None;
        }

        if was_resident {
            self.hlod.set_full(cell, false);
        } else {
            self.hlod.set_none(cell);
        }
        true
    }

    /// Explicit unload is a caller-owned operation: it must not
    /// half-succeed because a frame budget was reached.
    pub fn unload_cell(&mut self, scene: &mut Scene, cell: CellCoord, save: bool) -> bool {
        self.unload_cell_impl(scene, cell, save, false)
    }

    pub fn unload_all(&mut self, scene: &mut Scene) {
        let mut cells: Vec<CellCoord> = self
            .cells
            .iter()
            .filter(|(cell, entry)| {
                entry.state != CellStreamState::Unloaded || !self.owned_entities(**cell).is_empty()
            })
            .map(|(cell, _)| *cell)
            .collect();
        cells.sort();
        for cell in cells {
            self.unload_cell_impl(scene, cell, true, false);
        }
        for entry in self.cells.values_mut() {
            entry.budget_blocked = false;
        }
        self.hlod.clear();
    }

    fn drain_results(&mut self) {
        {
            let mut state = self.queue.state.lock().expect("queue mutex poisoned");
            for (_, result) in std::mem::take(&mut state.completed) {
                self.deferred.push(result);
            }
        }
        // Ordered mode keeps request order. Out-of-order mode applies
        // ready cells in the order their reads finished, which is the
        // point of the v2 option. Either way repeated drains stay
        // deterministic for the same completions.
        if self.config.out_of_order_commit {
            self.deferred.sort_by_key(|result| result.completion);
        } else {
            self.deferred.sort_by_key(|result| result.sequence);
        }
    }

    fn distance_squared(&self, cell: CellCoord, viewer: Vec3) -> f64 {
        let center = self.grid.cell_center(cell);
        let dx = center.x as f64 - viewer.x as f64;
        let dz = center.z as f64 - viewer.z as f64;
        dx * dx + dz * dz
    }

    fn commit(
        &mut self,
        scene: &mut Scene,
        result: PendingResult,
        committed_bytes: &mut usize,
        respect_memory_budget: bool,
    ) -> bool {
        let (state, generation) = {
            let entry = self.runtime(result.cell);
            (entry.state, entry.generation)
        };
        if state != CellStreamState::Loading || generation != result.generation {
            self.counters.stale_results += 1;
            return false;
        }

        if result.status == CellReadStatus::Error {
            let entry = self.runtime(result.cell);
            entry.state = CellStreamState::Failed;
            entry.has_pending_sequence = false;
            self.counters.load_failures += 1;
            return false;
        }

        if result.status == CellReadStatus::Missing || result.bytes.is_empty() {
            let frame = self.frame;
            let entry = self.runtime(result.cell);
            entry.state = CellStreamState::Loaded;
            entry.payload_bytes = 0;
            // Keep any entities assigned while the read was in flight;
            // only the loaded payload contributes no new owned entities.
            entry.size_hint_bytes = 0;
            entry.lod = CellLod::Full;
            entry.last_touch_frame = frame;
            entry.dirty = false;
            entry.budget_blocked = false;
            entry.has_pending_sequence = false;
            self.hlod.set_full(result.cell, true);
            self.counters.cells_loaded += 1;
            self.counters.cells_committed += 1;
            return true;
        }

        // The additive loader reports exactly the entities it created.
        let created = match apply_additive(scene, &result.bytes) {
            Some(created) => created,
            None => {
                // The additive loader reports whatever it created before
                // a late component failure; apply_additive already
                // destroyed it so a rejected cell never leaves a
                // partial actor set in the scene.
                let entry = self.runtime(result.cell);
                entry.state = CellStreamState::Failed;
                entry.has_pending_sequence = false;
                self.counters.load_failures += 1;
                return false;
            }
        };

        let cell_bytes =
            result.bytes.len() + created.len() * self.config.entity_memory_estimate;
        if respect_memory_budget
            && self.estimated_bytes + cell_bytes > self.config.memory_budget_bytes
        {
            // Roll the partial cell back: streaming must never silently
            // exceed the configured resident budget.
            for entity in &created {
                if scene.valid(*entity) {
                    scene.destroy(*entity);
                }
                self.entity_layers.remove(entity);
            }
            let entry = self.runtime(result.cell);
            entry.state = CellStreamState::Unloaded;
            entry.generation += 1;
            entry.budget_blocked = true;
            entry.has_pending_sequence = false;
            self.counters.budget_rejections += 1;
            return false;
        }

        self.owned.entry(result.cell).or_default().extend(created.iter().copied());
        for &entity in &created {
            self.owner_by_entity.insert(entity, result.cell);
            self.remember_entity_layers(entity, scene);
            // Visibility is per-entity, so the commit never walks the
            // other cells.
            self.apply_layer_visibility_to(entity, scene);
        }

        self.counters.last_commit_entities = created.len();
        self.counters.total_commit_entities += created.len() as u64;

        let frame = self.frame;
        let payload_len = result.bytes.len();
        {
            let entry = self.runtime(result.cell);
            entry.state = CellStreamState::Loaded;
            entry.payload_bytes = payload_len;
            // `created` are the entities the load added. Any entities
            // assigned to the cell while it was loading are already
            // counted, so accumulate rather than overwrite; unload
            // subtracts the same total.
            entry.entity_count += created.len();
            entry.size_hint_bytes = payload_len;
            entry.lod = CellLod::Full;
            entry.last_touch_frame = frame;
            entry.dirty = false;
            entry.budget_blocked = false;
            entry.has_pending_sequence = false;
        }

        self.loaded_bytes += payload_len;
        self.estimated_bytes += cell_bytes;
        // The per-update byte gate is payload-only: the entity apply
        // cost is only known after the cell is loaded, so it is enforced
        // by the resident memory budget above, not by the pre-commit
        // byte check.
        *committed_bytes += payload_len;
        self.hlod.set_full(result.cell, true);
        self.counters.cells_loaded += 1;
        self.counters.cells_committed += 1;
        true
    }

    fn commit_ready(&mut self, scene: &mut Scene, blocking: bool) {
        self.advance_commit_sequence();
        let mut committed_bytes = 0usize;
        let mut committed_entities = 0usize;
        let mut commits = 0u32;
        while !self.deferred.is_empty() {
            if self.config.max_commit_entities_per_update != 0
                && committed_entities >= self.config.max_commit_entities_per_update
            {
                self.counters.entity_budget_deferrals += 1;
                break;
            }
            let front_sequence = self.deferred[0].sequence;
            if front_sequence < self.next_commit_sequence {
                // Stale result: a canceled generation or an
                // already-retired request.
                self.deferred.remove(0);
                continue;
            }
            if !self.config.out_of_order_commit && front_sequence > self.next_commit_sequence {
                // A predecessor is still in flight. Even if this result
                // finished first, it waits so the commit order matches
                // request order.
                self.advance_commit_sequence();
                if self.deferred[0].sequence > self.next_commit_sequence {
                    break;
                }
                continue;
            }

            if !blocking {
                if commits >= self.config.max_commits_per_update {
                    break;
                }
                if committed_bytes > 0
                    && committed_bytes + self.deferred[0].bytes.len()
                        > self.config.max_commit_bytes_per_update
                {
                    // Payload bytes only; the entity apply cost is
                    // bounded by the resident memory budget after the
                    // load, not known here.
                    break;
                }
                if self.config.max_commit_entities_per_update != 0
                    && committed_entities + self.deferred[0].entity_count as usize
                        > self.config.max_commit_entities_per_update
                {
                    // The worker already parsed the payload, so this is
                    // the exact entity count: no overshoot by committing
                    // a whole cell blindly.
                    self.counters.entity_budget_deferrals += 1;
                    break;
                }
            }

            let result = self.deferred.remove(0);
            let committed_cell = result.cell;
            let upload_estimate = result.upload_bytes_estimate;
            let committed_generation = result.generation;
            // In ordered mode the commit itself advances the frontier.
            // In out-of-order mode it must not: the frontier still
            // tracks the oldest uncommitted request, and commit()
            // rejects stale generations independently.
            if !self.config.out_of_order_commit {
                self.next_commit_sequence += 1;
            }
            if self.commit(scene, result, &mut committed_bytes, true) {
                self.last_commit_batch.push(committed_cell);
                committed_entities += self.counters.last_commit_entities;
                self.counters.last_commit_upload_bytes = upload_estimate;
                self.counters.total_upload_bytes += upload_estimate as u64;
                if self.config.upload_scheduling {
                    self.uploads.submit(UploadRequest {
                        key: cell_coord_hash(committed_cell) as u64,
                        bytes: upload_estimate,
                        priority: 0, // FIFO across cells
                        generation: committed_generation,
                    });
                }
            }
            commits += 1;
        }
    }

    fn update_lod(&mut self, focuses: &[StreamingFocus]) {
        let proxy_radius = self.max_hlod_radius(focuses);
        for entry in self.cells.values_mut() {
            entry.lod = CellLod::None;
        }
        if focuses.is_empty() {
            return;
        }
        let cells: Vec<CellCoord> = self.cells.keys().copied().collect();
        for cell in cells {
            let represented = self.nearest_hlod_distance(cell, focuses) <= proxy_radius;
            if !represented {
                continue;
            }
            let distance_m = self.nearest_distance_squared(cell, focuses).sqrt();
            let coarse_distance = self.config.lod_coarse_distance_m <= 0.0
                || distance_m <= f64::from(self.config.lod_coarse_distance_m);
            let fallback_for_missing = self.config.lod_fallback_for_missing;
            let entry = self.runtime(cell);
            if entry.state == CellStreamState::Loaded {
                // A committed cell is the fine representation. The
                // renderer still applies its own distance handoff inside
                // the draw plan.
                entry.lod = CellLod::Full;
            } else if fallback_for_missing {
                // Missing or budget-deferred fine cell: its parent
                // coarse representation keeps the cell on screen
                // instead of a hole.
                entry.lod = if coarse_distance {
                    CellLod::Coarse
                } else {
                    CellLod::Group
                };
            }
        }
    }

    fn recompute_resident_bytes(&mut self) {
        self.loaded_bytes = 0;
        self.estimated_bytes = 0;
        for entry in self.cells.values() {
            if entry.state != CellStreamState::Loaded {
                continue;
            }
            self.loaded_bytes += entry.payload_bytes;
            self.estimated_bytes +=
                entry.payload_bytes + entry.entity_count * self.config.entity_memory_estimate;
        }
    }

    // --- data layers ---------------------------------------------------

    fn initialize_layer_state(&mut self) {
        self.layer_active.clear();
        self.layer_visible.clear();
        self.layer_policy.clear();
        if let Some(asset) = &self.asset {
            let asset = asset.lock().expect("world asset mutex poisoned");
            for definition in asset.layers().definitions() {
                self.layer_active
                    .insert(definition.name.clone(), definition.initially_active);
                self.layer_visible
                    .insert(definition.name.clone(), definition.editor_visible);
                self.layer_policy
                    .insert(definition.name.clone(), definition.policy as u8);
            }
        }
        if self.layer_active.is_empty() {
            self.layer_active.insert("Default".to_string(), true);
            self.layer_visible.insert("Default".to_string(), true);
            self.layer_policy
                .insert("Default".to_string(), crate::world_asset::DataLayerPolicy::Runtime as u8);
        }
        self.rebuild_always_loaded_cells();
    }

    fn rebuild_always_loaded_cells(&mut self) {
        self.always_loaded_cells.clear();
        let Some(asset) = self.asset.clone() else {
            return;
        };
        // The asset owns the actor table; derive the always-loaded set
        // from it so a runtime toggle is reflected on the next update.
        let mut always: Vec<CellCoord> = Vec::new();
        {
            let asset = asset.lock().expect("world asset mutex poisoned");
            for actor in asset.actors() {
                let is_always = actor.layers.iter().any(|name| {
                    self.layer_policy.get(name).copied()
                        == Some(crate::world_asset::DataLayerPolicy::AlwaysLoaded as u8)
                        && self.data_layer_active(name)
                });
                if is_always {
                    always.push(actor.cell);
                }
            }
        }
        always.sort();
        always.dedup();
        self.always_loaded_cells = always;
    }

    /// Attaches (or detaches, with `None`) the world asset supplying
    /// layer definitions and the actor index, then refreshes layer
    /// visibility against `scene`.
    pub fn attach_world_asset(&mut self, asset: Option<Arc<Mutex<WorldAsset>>>, scene: &mut Scene) {
        self.asset = asset;
        self.initialize_layer_state();
        self.refresh_layer_visibility(scene);
    }

    pub fn world_asset(&self) -> Option<Arc<Mutex<WorldAsset>>> {
        self.asset.clone()
    }

    fn layer_known(&self, name: &str) -> bool {
        self.layer_active.contains_key(name)
    }

    pub fn data_layer_names(&self) -> Vec<String> {
        self.layer_active.keys().cloned().collect()
    }

    pub fn data_layer_active(&self, name: &str) -> bool {
        self.layer_active.get(name).copied().unwrap_or(true)
    }

    pub fn data_layer_editor_visible(&self, name: &str) -> bool {
        self.layer_visible.get(name).copied().unwrap_or(true)
    }

    pub fn set_data_layer_active(&mut self, name: &str, active: bool, scene: &mut Scene) -> bool {
        let Some(current) = self.layer_active.get_mut(name) else {
            return false;
        };
        if *current == active {
            return true;
        }
        *current = active;
        self.counters.layer_toggles += 1;
        self.rebuild_always_loaded_cells();
        self.refresh_layer_visibility(scene);
        true
    }

    pub fn set_data_layer_editor_visible(
        &mut self,
        name: &str,
        visible: bool,
        scene: &mut Scene,
    ) -> bool {
        let Some(current) = self.layer_visible.get_mut(name) else {
            return false;
        };
        if *current == visible {
            return true;
        }
        *current = visible;
        self.counters.layer_toggles += 1;
        self.refresh_layer_visibility(scene);
        true
    }

    pub fn entity_layer_active(&self, entity: Entity) -> bool {
        let Some(layers) = self.entity_layers.get(&entity) else {
            return true;
        };
        for name in layers {
            if self.layer_active.get(name) == Some(&false) {
                return false;
            }
            if self.layer_visible.get(name) == Some(&false) {
                return false;
            }
        }
        true
    }

    pub fn entity_layers(&self, entity: Entity) -> Vec<String> {
        self.entity_layers.get(&entity).cloned().unwrap_or_default()
    }

    /// Allocation-free view of the per-entity layer list. The slice is
    /// owned by the partition and stays valid until the next streaming
    /// update touching that entity.
    pub fn entity_layers_ref(&self, entity: Entity) -> &[String] {
        match self.entity_layers.get(&entity) {
            Some(layers) => layers,
            None => &[],
        }
    }

    pub fn entities_in_layer(&self, name: &str) -> Vec<Entity> {
        let mut result: Vec<Entity> = self
            .entity_layers
            .iter()
            .filter(|(_, layers)| layers.iter().any(|layer| layer == name))
            .map(|(&entity, _)| entity)
            .collect();
        result.sort_unstable();
        result
    }

    fn remember_entity_layers(&mut self, entity: Entity, scene: &Scene) {
        let mut layers: Vec<String> = Vec::new();
        if let Some(asset) = self.asset.clone() {
            if let Some(name) = scene.get::<NameComponent>(entity) {
                let asset = asset.lock().expect("world asset mutex poisoned");
                if let Some(record) = asset.find_actor_by_name(&name.name) {
                    layers = record.layers.clone();
                }
            }
        }
        if layers.is_empty() {
            layers.push("Default".to_string());
        }
        self.entity_layers.insert(entity, layers);
    }

    fn apply_layer_visibility_to(&mut self, entity: Entity, scene: &mut Scene) {
        if !scene.valid(entity) {
            return;
        }
        let visible = self.entity_layer_active(entity);
        let hidden = scene.has::<HiddenTag>(entity);
        if visible && hidden {
            scene.remove_component::<HiddenTag>(entity);
        } else if !visible && !hidden {
            scene.add_component(entity, HiddenTag);
        }
    }

    fn refresh_layer_visibility(&mut self, scene: &mut Scene) {
        let entities: Vec<Entity> = self.owner_by_entity.keys().copied().collect();
        for entity in entities {
            self.apply_layer_visibility_to(entity, scene);
        }
    }

    // --- streaming helpers ----------------------------------------------

    fn cell_is_streamable(&self, cell: CellCoord) -> bool {
        let Some(asset) = self.asset.clone() else {
            return true;
        };
        let asset = asset.lock().expect("world asset mutex poisoned");
        let indices = asset.actors_in_cell(cell);
        if indices.is_empty() {
            return true;
        }
        for &index in indices {
            let record = &asset.actors()[index as usize];
            if record.layers.is_empty() {
                return true;
            }
            for name in &record.layers {
                let Some(&policy) = self.layer_policy.get(name) else {
                    // Unknown layers are authored data: keep them streaming.
                    return true;
                };
                if policy == crate::world_asset::DataLayerPolicy::Manual as u8 {
                    continue;
                }
                if self.data_layer_active(name) {
                    return true;
                }
            }
        }
        false
    }

    fn cell_range_scale(&self, cell: CellCoord) -> f32 {
        let Some(asset) = self.asset.clone() else {
            return 1.0;
        };
        let mut scale = 1.0f32;
        {
            let asset = asset.lock().expect("world asset mutex poisoned");
            for &index in asset.actors_in_cell(cell) {
                let record = &asset.actors()[index as usize];
                for name in &record.layers {
                    if let Some(definition) = asset.layers().find(name) {
                        if definition.policy == crate::world_asset::DataLayerPolicy::Runtime
                            && self.data_layer_active(name)
                        {
                            scale = scale.max(definition.loading_range_scale);
                        }
                    }
                }
            }
        }
        scale.clamp(0.25, 4.0)
    }

    fn cell_within_load_radius(&self, cell: CellCoord, focuses: &[StreamingFocus]) -> bool {
        focuses.iter().any(|focus| {
            self.grid
                .chebyshev_distance(cell, self.grid.cell_at(focus.predicted))
                <= focus.load_radius
        })
    }

    fn cell_beyond_unload_radius(&self, cell: CellCoord, focuses: &[StreamingFocus]) -> bool {
        if focuses.is_empty() {
            return true;
        }
        !focuses.iter().any(|focus| {
            self.grid.chebyshev_distance(cell, self.grid.cell_at(focus.position))
                <= focus.unload_radius
        })
    }

    fn nearest_distance_squared(&self, cell: CellCoord, focuses: &[StreamingFocus]) -> f64 {
        let center = self.grid.cell_center(cell);
        let mut best = f64::MAX;
        for focus in focuses {
            let point = focus.predicted;
            let dx = center.x as f64 - point.x as f64;
            let dz = center.z as f64 - point.z as f64;
            best = best.min(dx * dx + dz * dz);
        }
        best
    }

    fn nearest_hlod_distance(&self, cell: CellCoord, focuses: &[StreamingFocus]) -> i32 {
        if focuses.is_empty() {
            return i32::MAX;
        }
        focuses
            .iter()
            .map(|focus| self.grid.chebyshev_distance(cell, self.grid.cell_at(focus.position)))
            .min()
            .unwrap_or(i32::MAX)
    }

    fn max_hlod_radius(&self, focuses: &[StreamingFocus]) -> i32 {
        focuses.iter().map(|focus| focus.hlod_radius).max().unwrap_or(0)
    }

    fn evict_candidate(&mut self, scene: &mut Scene, active_focuses: &[StreamingFocus]) -> bool {
        let mut best: Option<CellCoord> = None;
        let mut best_distance = -1.0f64;
        let mut best_touch = u64::MAX;
        for (&cell, entry) in self.cells.iter() {
            if entry.state != CellStreamState::Loaded {
                continue;
            }
            if self.cell_within_load_radius(cell, active_focuses) {
                continue;
            }
            if self.always_loaded_cells.binary_search(&cell).is_ok() {
                continue;
            }
            let distance = self.nearest_distance_squared(cell, active_focuses);
            let better = match best {
                None => true,
                Some(current_best) => {
                    distance > best_distance
                        || (distance == best_distance && entry.last_touch_frame < best_touch)
                        || (distance == best_distance
                            && entry.last_touch_frame == best_touch
                            && current_best < cell)
                }
            };
            if better {
                best = Some(cell);
                best_distance = distance;
                best_touch = entry.last_touch_frame;
            }
        }
        let Some(best_cell) = best else {
            return false;
        };
        if self.unload_cell_impl(scene, best_cell, true, true) {
            self.last_evicted += 1;
            self.counters.cells_evicted += 1;
            return true;
        }
        false
    }

    /// Streaming tick around a single viewer focus.
    pub fn update_viewer(&mut self, scene: &mut Scene, viewer: Vec3, dt: f32) -> StreamingStats {
        let focus = StreamingFocus {
            name: "viewer".to_string(),
            position: viewer,
            predicted: viewer,
            load_radius: self.config.load_radius,
            unload_radius: self.config.unload_radius,
            hlod_radius: self.config.hlod_radius,
            ..StreamingFocus::default()
        };
        self.update_focuses(scene, &[focus], dt)
    }

    /// Streaming tick around a set of focuses. Requests, unloads,
    /// commits, and HLOD updates are all bounded by the config budgets.
    pub fn update_focuses(
        &mut self,
        scene: &mut Scene,
        focuses: &[StreamingFocus],
        dt: f32,
    ) -> StreamingStats {
        let clock = Instant::now();
        self.frame += 1;
        self.last_evicted = 0;
        self.last_commit_batch.clear();
        self.update_saves = 0;
        self.update_save_bytes = 0;
        // A deferred cell is retried every update; the flag is per-frame state.
        for entry in self.cells.values_mut() {
            entry.budget_blocked = false;
        }

        if self.config.hlod.enabled {
            self.hlod.update(dt);
        } else {
            self.hlod.clear();
        }

        self.drain_results();

        let active: Vec<StreamingFocus> = focuses
            .iter()
            .filter(|focus| focus.active)
            .cloned()
            .collect();

        // 1. Unload everything outside every focus's hysteresis radius,
        //    farthest first so a budget-constrained pass frees the least
        //    useful cells.
        let mut unload: Vec<CellCoord> = self
            .cells
            .iter()
            .filter(|(cell, entry)| {
                entry.state != CellStreamState::Unloaded
                    && !self.always_loaded_cells.binary_search(cell).is_ok()
                    && self.cell_beyond_unload_radius(**cell, &active)
            })
            .map(|(&cell, _)| cell)
            .collect();
        unload.sort_by(|a, b| {
            let distance_a = self.nearest_distance_squared(*a, &active);
            let distance_b = self.nearest_distance_squared(*b, &active);
            distance_b
                .partial_cmp(&distance_a)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| b.cmp(a))
        });
        for cell in unload {
            if self.unload_cell_impl(scene, cell, true, true) {
                self.last_evicted += 1;
                self.counters.cells_evicted += 1;
            }
        }

        let mut loaded_count = self
            .cells
            .values()
            .filter(|entry| entry.state == CellStreamState::Loaded)
            .count() as u32;

        // 2. Proxy range entries exist even if the cell was never loaded,
        //    so HLOD can represent the ring outside the full-detail radius.
        for focus in &active {
            let focus_cell = self.grid.cell_at(focus.position);
            if self.grid.contains(focus_cell) {
                for cell in self.grid.cells_in_radius(focus_cell, focus.hlod_radius) {
                    self.runtime(cell);
                }
            }
        }

        // 3. Evict resident cells outside the load radius until the cell
        //    cap and memory budget have room for at least one more cell.
        let inflight_estimate =
            self.queue.in_flight() as usize * self.config.unknown_cell_estimate_bytes;
        loop {
            let over_cells = loaded_count >= self.config.max_loaded_cells;
            let over_bytes = self.estimated_bytes
                + inflight_estimate
                + self.config.unknown_cell_estimate_bytes
                > self.config.memory_budget_bytes;
            if !over_cells && !over_bytes {
                break;
            }
            if !self.evict_candidate(scene, &active) {
                break;
            }
            loaded_count = loaded_count.saturating_sub(1);
        }

        // 4. Build the desired set as the union of every focus's load
        //    ring and the always-loaded layer cells. Range-scaled layers
        //    can grow a cell's ring; Manual-only cells are never
        //    requested by proximity.
        let mut max_range_scale = 1.0f32;
        if self.asset.is_some() {
            let runtime_layers: Vec<String> = self
                .layer_policy
                .iter()
                .filter(|entry| {
                    *entry.1 == crate::world_asset::DataLayerPolicy::Runtime as u8
                        && self.data_layer_active(entry.0)
                })
                .map(|(name, _)| name.clone())
                .collect();
            if let Some(asset) = self.asset.clone() {
                let asset = asset.lock().expect("world asset mutex poisoned");
                for name in &runtime_layers {
                    if let Some(definition) = asset.layers().find(name) {
                        max_range_scale = max_range_scale.max(definition.loading_range_scale);
                    }
                }
            }
        }
        max_range_scale = max_range_scale.clamp(1.0, 4.0);

        let mut desired: BTreeMap<CellCoord, f64> = BTreeMap::new();
        for focus in &active {
            let focus_cell = self.grid.cell_at(focus.predicted);
            if !self.grid.contains(focus_cell) {
                continue;
            }
            let search_radius =
                (focus.load_radius as f32 * max_range_scale).ceil() as i32;
            for cell in self.grid.cells_in_radius(focus_cell, search_radius) {
                let scale = self.cell_range_scale(cell);
                if self.grid.chebyshev_distance(cell, focus_cell) as f32
                    > focus.load_radius as f32 * scale
                {
                    continue;
                }
                if !self.cell_is_streamable(cell) {
                    continue;
                }
                let distance = self.nearest_distance_squared(cell, &active);
                match desired.entry(cell) {
                    std::collections::btree_map::Entry::Vacant(slot) => {
                        slot.insert(distance);
                    }
                    std::collections::btree_map::Entry::Occupied(mut slot) => {
                        if distance < *slot.get() {
                            *slot.get_mut() = distance;
                        }
                    }
                }
            }
        }
        for cell in self.always_loaded_cells.clone() {
            if !self.grid.contains(cell) || !self.cell_is_streamable(cell) {
                continue;
            }
            desired
                .entry(cell)
                .or_insert_with(|| self.nearest_distance_squared(cell, &active));
        }

        // Cancellation: a cell that left the desired load ring while
        // still inside the unload hysteresis must not keep a worker
        // busy or consume in-flight budget. Queued requests are removed
        // immediately; an in-flight read is retired and its stale result
        // is dropped on arrival.
        let to_cancel: Vec<CellCoord> = self
            .cells
            .iter()
            .filter(|(cell, entry)| {
                entry.state == CellStreamState::Loading && !desired.contains_key(cell)
            })
            .map(|(&cell, _)| cell)
            .collect();
        for cell in to_cancel {
            self.cancel_load(cell);
        }

        // Residency touch for LRU eviction: every cell still in the
        // desired set is recently used this frame.
        for &cell in desired.keys() {
            self.runtime(cell).last_touch_frame = self.frame;
        }

        let mut ordered: Vec<CellCoord> = desired.keys().copied().collect();
        ordered.sort_by(|a, b| {
            let distance_a = desired[a];
            let distance_b = desired[b];
            distance_a
                .partial_cmp(&distance_b)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.cmp(b))
        });

        for cell in ordered {
            let (state, budget_blocked) = {
                let entry = self.runtime(cell);
                (entry.state, entry.budget_blocked)
            };
            if state != CellStreamState::Unloaded || budget_blocked {
                continue;
            }

            let resident = self
                .cells
                .values()
                .filter(|entry| {
                    entry.state == CellStreamState::Loaded
                        || entry.state == CellStreamState::Loading
                })
                .count() as u32;
            if resident >= self.config.max_loaded_cells {
                if !self.evict_candidate(scene, &active) {
                    // The cell is desired but the cap cannot be satisfied
                    // without evicting a pinned cell. It is deferred to
                    // the next update, not silently dropped from the
                    // desired set.
                    self.runtime(cell).budget_blocked = true;
                    self.counters.budget_skips += 1;
                    continue;
                }
            }

            if self.queue.in_flight() >= self.config.max_in_flight {
                self.runtime(cell).budget_blocked = true;
                self.counters.budget_skips += 1;
                continue;
            }
            let estimate = {
                let hint = self.runtime(cell).size_hint_bytes;
                if hint > 0 {
                    hint
                } else {
                    self.config.unknown_cell_estimate_bytes
                }
            };
            let pending_bytes =
                self.queue.in_flight() as usize * self.config.unknown_cell_estimate_bytes;
            if self.estimated_bytes + pending_bytes + estimate > self.config.memory_budget_bytes {
                self.runtime(cell).budget_blocked = true;
                self.counters.budget_skips += 1;
                continue;
            }
            let mut error = String::new();
            if !self.request_load(cell, &mut error) {
                self.runtime(cell).budget_blocked = true;
                self.counters.budget_skips += 1;
            }
        }

        // A synchronous source produces its result inline; move those
        // results to the deferred queue so the commit pass below can
        // consume them in the same update. Async workers may also have
        // finished, so drain unconditionally.
        self.drain_results();

        // 5. Pace commits in sequence order under the frame's commit budget.
        //    Deferred results stay queued for the next update.
        let commit_clock = Instant::now();
        self.commit_ready(scene, false);
        self.counters.last_commit_ms = commit_clock.elapsed().as_secs_f32() * 1000.0;
        self.counters.max_commit_ms = self.counters.max_commit_ms.max(self.counters.last_commit_ms);

        // 6. Refresh HLOD representation for every tracked cell and drop
        //    empty entries that left the proxy range.
        let max_proxy_radius = self.max_hlod_radius(&active);
        let mut drop: Vec<CellCoord> = Vec::new();
        let tracked: Vec<CellCoord> = self.cells.keys().copied().collect();
        for cell in tracked {
            let distance = self.nearest_hlod_distance(cell, &active);
            let resident = self.state(cell) == CellStreamState::Loaded;
            if self.config.hlod.enabled {
                if resident {
                    self.hlod.set_full(cell, true);
                } else if distance <= max_proxy_radius {
                    self.hlod.set_full(cell, false);
                } else {
                    self.hlod.set_none(cell);
                }
            }
            let entry = self.runtime(cell);
            if !resident
                && distance > max_proxy_radius
                && entry.state == CellStreamState::Unloaded
                && !entry.dirty
                && self.owned_entities(cell).is_empty()
            {
                drop.push(cell);
            }
        }
        for cell in drop {
            self.cells.remove(&cell);
        }

        // 7. Deterministic per-cell LOD selection for this frame's focus set.
        self.update_lod(&active);

        if self.config.upload_scheduling && self.config.upload_sink.is_some() {
            let plan = self.uploads.plan();
            for item in &plan {
                let accepted = {
                    let sink = self
                        .config
                        .upload_sink
                        .as_mut()
                        .expect("checked above");
                    sink(item)
                };
                if accepted {
                    if generation_completion_enabled() {
                        self.uploads.complete_with_generation(item.key, item.generation);
                    } else {
                        self.uploads.complete(item.key);
                    }
                }
            }
        }

        self.counters.last_update_ms = clock.elapsed().as_secs_f32() * 1000.0;
        self.counters.max_update_ms = self.counters.max_update_ms.max(self.counters.last_update_ms);
        self.stats(Some(scene))
    }

    /// Blocks until every in-flight read has completed and been committed.
    pub fn flush(&mut self, scene: &mut Scene) {
        self.last_commit_batch.clear();
        loop {
            {
                let mut state = self.queue.state.lock().expect("queue mutex poisoned");
                while state.in_flight > 0 {
                    state = self
                        .queue
                        .done_cv
                        .wait(state)
                        .expect("queue mutex poisoned");
                }
            }
            self.drain_results();
            self.advance_commit_sequence();
            if self.deferred.is_empty() {
                return;
            }
            self.commit_ready(scene, true);
            if self.deferred.is_empty() {
                return;
            }
            // A result can only remain when its sequence is retired but
            // the retired-set bookkeeping has not advanced yet; loop
            // once more.
            self.advance_commit_sequence();
            if !self.deferred.is_empty()
                && self.deferred[0].sequence > self.next_commit_sequence
            {
                return;
            }
        }
    }

    /// Non-blocking poll; commits deferred results under the per-update budgets.
    pub fn poll(&mut self, scene: &mut Scene) -> StreamingStats {
        self.last_commit_batch.clear();
        self.drain_results();
        self.commit_ready(scene, false);
        self.stats(Some(scene))
    }

    /// Per-frame diagnostics snapshot. The hidden/active census counts
    /// come from `scene` when provided (the C++ lane reads its borrowed
    /// scene; with no scene attached they report zero).
    pub fn stats(&self, scene: Option<&Scene>) -> StreamingStats {
        let mut result = self.counters.clone();

        result.uploads_pending = self.uploads.pending_count();
        result.uploads_planned = self.uploads.planned as u32;
        result.uploads_deferred_bytes = self.uploads.deferred_bytes;

        for entry in self.cells.values() {
            match entry.state {
                CellStreamState::Loaded => result.loaded_cells += 1,
                CellStreamState::Loading => result.loading_cells += 1,
                CellStreamState::Unloaded if entry.budget_blocked => {
                    result.deferred_cells += 1;
                }
                _ => {}
            }
            match entry.lod {
                CellLod::Full => result.lod_full_cells += 1,
                CellLod::Coarse => result.lod_coarse_cells += 1,
                CellLod::Group => result.lod_group_cells += 1,
                CellLod::None => {}
            }
        }

        result.pending_requests = self.queue.in_flight() as usize;
        result.pending_commits = self.deferred.len();
        result.proxy_cells = self.hlod.proxy_count();
        result.hlod_cells = result.proxy_cells;
        result.owned_entities = self.owner_by_entity.len();
        result.loaded_bytes = self.loaded_bytes;
        result.estimated_bytes = self.estimated_bytes;
        result.resident_budget_bytes = self.config.memory_budget_bytes;
        result.data_layers = self.layer_active.len();
        result.always_loaded_cells = self.always_loaded_cells.len();
        if let Some(scene) = scene {
            for &entity in self.owner_by_entity.keys() {
                if !scene.valid(entity) {
                    continue;
                }
                if scene.has::<HiddenTag>(entity) {
                    result.hidden_by_layer += 1;
                } else {
                    result.active_entities += 1;
                }
            }
        }
        result
    }

    /// Per-frame diagnostics census (a debugging dump, not a hot path).
    pub fn census(&self, scene: Option<&Scene>) -> StreamingCensus {
        let current = self.stats(scene);
        let mut result = StreamingCensus {
            frame: self.frame,
            loaded: current.loaded_cells,
            pending: current.pending_requests,
            evicted: self.last_evicted,
            deferred: current.deferred_cells,
            hlod: current.hlod_cells,
            lod_full: current.lod_full_cells,
            lod_coarse: current.lod_coarse_cells,
            lod_group: current.lod_group_cells,
            bytes_resident: current.estimated_bytes,
            bytes_budget: self.config.memory_budget_bytes,
            bytes_pending_estimate: current.pending_requests
                * self.config.unknown_cell_estimate_bytes,
            last_update_ms: current.last_update_ms,
            last_commit_ms: current.last_commit_ms,
            failed: 0,
        };
        for entry in self.cells.values() {
            if entry.state == CellStreamState::Failed {
                result.failed += 1;
            }
        }
        result
    }

    /// Detaches the borrowed scene used by stats()/census() and layer
    /// toggles. In this lane the scene is never borrowed (operations
    /// take it as a parameter), so this is a no-op kept for API parity.
    pub fn detach_scene(&mut self) {}

    /// Current LOD tier for a tracked cell. Deterministic: a pure
    /// function of the last update's focus set, residency and the
    /// configured distances.
    pub fn lod_level(&self, cell: CellCoord) -> CellLod {
        self.cells.get(&cell).map(|e| e.lod).unwrap_or_default()
    }

    /// Cells that were desired but could not be admitted by the budget
    /// in the last update. They remain queued for the next update,
    /// never dropped.
    pub fn deferred_cells(&self) -> Vec<CellCoord> {
        let mut result: Vec<CellCoord> = self
            .cells
            .iter()
            .filter(|(_, entry)| {
                entry.state == CellStreamState::Unloaded && entry.budget_blocked
            })
            .map(|(&cell, _)| cell)
            .collect();
        result.sort_unstable();
        result
    }

    /// Cells committed by the last update()/poll()/flush(), in commit
    /// order (request sequence order).
    pub fn last_commit_batch(&self) -> &[CellCoord] {
        &self.last_commit_batch
    }

    pub fn frame(&self) -> u64 {
        self.frame
    }

    /// Drops Failed cells so update() may retry them.
    pub fn clear_failures(&mut self) {
        self.cells
            .retain(|_, entry| entry.state != CellStreamState::Failed);
        for entry in self.cells.values_mut() {
            entry.budget_blocked = false;
        }
    }
}

impl Drop for Mosaic {
    fn drop(&mut self) {
        self.stop_workers();
    }
}

fn columns_clamp_radius(value: i32, minimum: i32, maximum: i32) -> i32 {
    value.clamp(minimum, maximum)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::binary_scene::save_scene;
    use crate::components::TransformComponent;

    fn donor_scene_with_entities(count: u32) -> Scene {
        let mut scene = Scene::new();
        for _ in 0..count {
            let entity = scene.create_with_transform();
            scene.set_name(entity, "actor");
        }
        scene
    }

    fn sync_config() -> StreamingConfig {
        StreamingConfig {
            asynchronous: false,
            load_radius: 1,
            unload_radius: 2,
            hlod_radius: 3,
            max_loaded_cells: 64,
            max_in_flight: 4,
            ..StreamingConfig::default()
        }
    }

    #[test]
    fn grid_cell_math() {
        let grid = CellGrid::new(CellGridConfig {
            cell_size: 100.0,
            cells_x: 4,
            cells_z: 4,
            origin_x: 0.0,
            origin_z: 0.0,
            min_y: -10.0,
            max_y: 10.0,
        });
        assert_eq!(grid.cell_at(Vec3::new(150.0, 0.0, 250.0)), CellCoord { x: 1, z: 2 });
        assert_eq!(grid.cell_at(Vec3::new(-1.0, 0.0, 0.0)), CellCoord { x: -1, z: 0 });
        assert!(grid.contains(CellCoord { x: 3, z: 3 }));
        assert!(!grid.contains(CellCoord { x: 4, z: 0 }));
        assert_eq!(grid.chebyshev_distance(CellCoord { x: 0, z: 0 }, CellCoord { x: 3, z: 1 }), 3);
        let ring = grid.cells_in_radius(CellCoord { x: 0, z: 0 }, 1);
        assert_eq!(ring.len(), 4);
        let bounds = grid.cell_bounds(CellCoord { x: 1, z: 1 });
        assert_eq!(bounds.min.x, 100.0);
        assert_eq!(bounds.max.y, 10.0);
    }

    #[test]
    fn memory_source_roundtrip_and_failures() {
        let source = InMemoryCellSource::new();
        let cell = CellCoord { x: 1, z: 2 };
        assert_eq!(source.read(cell).status, CellReadStatus::Missing);
        source.set_cell(cell, vec![1, 2, 3]);
        let read = source.read(cell);
        assert_eq!(read.status, CellReadStatus::Ok);
        assert_eq!(read.bytes, vec![1, 2, 3]);
        source.set_fail_reads(true);
        assert_eq!(source.read(cell).status, CellReadStatus::Error);
        source.set_fail_reads(false);
        source.set_fail_writes(true);
        assert!(source.write(cell, &[9]).is_err());
    }

    #[test]
    fn streaming_loads_commits_and_unloads_cells() {
        let donor = donor_scene_with_entities(2);
        let payload = save_scene(&donor);
        let source = Arc::new(InMemoryCellSource::new());
        source.set_cell(CellCoord { x: 0, z: 0 }, payload);
        source.set_cell(CellCoord { x: 1, z: 0 }, save_scene(&donor_scene_with_entities(1)));

        let mut mosaic = Mosaic::new(
            CellGrid::new(CellGridConfig {
                cell_size: 100.0,
                cells_x: 4,
                cells_z: 4,
                ..CellGridConfig::default()
            }),
            source,
            sync_config(),
        );
        let mut scene = Scene::new();
        let stats = mosaic.update_viewer(&mut scene, Vec3::new(50.0, 0.0, 50.0), 0.016);
        assert!(stats.loaded_cells >= 1, "stats={stats:?}");
        assert!(mosaic.is_loaded(CellCoord { x: 0, z: 0 }));
        assert_eq!(mosaic.owned_entities(CellCoord { x: 0, z: 0 }).len(), 2);
        assert!(scene.live_count() >= 2);

        // Moving the viewer far away evicts the cells.
        let stats = mosaic.update_viewer(&mut scene, Vec3::new(100_000.0, 0.0, 0.0), 0.016);
        assert!(!mosaic.is_loaded(CellCoord { x: 0, z: 0 }));
        assert_eq!(mosaic.owned_entities(CellCoord { x: 0, z: 0 }).len(), 0);
        assert!(stats.cells_evicted >= 1 || stats.loaded_cells == 0);
    }

    #[test]
    fn explicit_request_load_and_unload_roundtrip() {
        let donor = donor_scene_with_entities(1);
        let source = Arc::new(InMemoryCellSource::new());
        source.set_cell(CellCoord { x: 2, z: 2 }, save_scene(&donor));
        let mut mosaic = Mosaic::new(
            CellGrid::new(CellGridConfig {
                cell_size: 100.0,
                cells_x: 4,
                cells_z: 4,
                ..CellGridConfig::default()
            }),
            source,
            sync_config(),
        );
        let mut scene = Scene::new();
        let mut error = String::new();
        assert!(mosaic.request_load(CellCoord { x: 2, z: 2 }, &mut error));
        mosaic.flush(&mut scene);
        assert!(mosaic.is_loaded(CellCoord { x: 2, z: 2 }));
        assert!(mosaic.unload_cell(&mut scene, CellCoord { x: 2, z: 2 }, true));
        assert!(!mosaic.is_loaded(CellCoord { x: 2, z: 2 }));
    }

    #[test]
    fn save_and_reload_cell_payload() {
        let donor = donor_scene_with_entities(1);
        let source = Arc::new(InMemoryCellSource::new());
        source.set_cell(CellCoord { x: 0, z: 0 }, save_scene(&donor));
        let mut mosaic = Mosaic::new(
            CellGrid::new(CellGridConfig {
                cell_size: 100.0,
                cells_x: 4,
                cells_z: 4,
                ..CellGridConfig::default()
            }),
            source.clone(),
            sync_config(),
        );
        let mut scene = Scene::new();
        mosaic.update_viewer(&mut scene, Vec3::new(50.0, 0.0, 50.0), 0.016);
        assert!(mosaic.is_loaded(CellCoord { x: 0, z: 0 }));
        let mut error = String::new();
        assert!(mosaic.save_cell(&scene, CellCoord { x: 0, z: 0 }, &mut error));
        let saved = source.cell_bytes(CellCoord { x: 0, z: 0 });
        assert!(!saved.is_empty());
        let mut restored = Scene::new();
        assert!(crate::binary_scene::load_scene(&mut restored, &saved));
        assert_eq!(restored.live_count(), 1);
    }

    #[test]
    fn handoff_fades_proxy_out_for_full_cells() {
        let mut handoff = HlodHandoff::new(HlodHandoffConfig {
            enabled: true,
            fade_in_seconds: 0.1,
            fade_out_seconds: 0.1,
        });
        let cell = CellCoord { x: 0, z: 0 };
        handoff.set_full(cell, false);
        assert_eq!(handoff.representation(cell), CellRepresentation::Proxy);
        assert_eq!(handoff.proxy_count(), 1);
        handoff.set_full(cell, true);
        handoff.update(0.05);
        assert!((handoff.proxy_alpha(cell) - 0.5).abs() < 1e-6);
        handoff.update(0.05);
        assert_eq!(handoff.proxy_alpha(cell), 0.0);
        assert_eq!(handoff.proxy_count(), 0);
        handoff.set_none(cell);
        assert_eq!(handoff.representation(cell), CellRepresentation::None);
    }

    #[test]
    fn upload_queue_prioritizes_and_caps() {
        let mut queue = UploadQueue::default();
        queue.set_byte_budget(100);
        queue.set_max_items(2);
        queue.submit(UploadRequest { key: 1, bytes: 60, priority: 0, generation: 0 });
        queue.submit(UploadRequest { key: 2, bytes: 60, priority: 5, generation: 0 });
        queue.submit(UploadRequest { key: 3, bytes: 30, priority: 1, generation: 0 });
        let plan = queue.plan();
        // Priority first: key2 (60) then key3 (30); key1 would exceed budget.
        assert_eq!(plan.len(), 2);
        assert_eq!(plan[0].key, 2);
        queue.complete(plan[0].key);
        assert_eq!(queue.pending_count(), 2);
        queue.clear();
        assert_eq!(queue.pending_count(), 0);
    }

    #[test]
    fn transform_component_presence_does_not_deadlock_save() {
        // Smoke: a scene with transform components survives the filtered
        // save used by save_cell (exercises the component save path).
        let mut donor = Scene::new();
        let entity = donor.create_with_transform();
        let _ = donor.get::<TransformComponent>(entity);
        let bytes = save_filtered(&donor, &[entity]);
        let mut restored = Scene::new();
        assert!(crate::binary_scene::load_scene(&mut restored, &bytes));
        assert_eq!(restored.live_count(), 1);
    }
}


