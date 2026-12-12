//! The authored Mosaic world asset: configuration, data layers, actor
//! table, and the spatial index used by streaming and the editor. The
//! manifest is a deterministic, line-oriented text document; actor
//! payloads live in one file per actor next to it (see
//! [`ActorFileCellSource`]), never inside the manifest.
//!
//! Cell/actor payloads in this Rust lane are WHLS binary documents
//! (the crate's canonical scene format) rather than the C++ lane's
//! .whalescene JSON; the manifest text format is unchanged.

use crate::binary_scene::{build_into, parse_document, save_scene};
use crate::components::{NameComponent, TransformComponent};
use crate::math::{Aabb, Vec3};
use crate::mosaic::{save_filtered, CellCoord, CellGrid, CellGridConfig, CellReadResult, CellSource};
use crate::registry::Scene;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::hash::{Hash, Hasher};
use std::path::{Path, PathBuf};
use std::sync::Mutex;

fn aabb_center(bounds: &Aabb) -> Vec3 {
    Vec3::new(
        (bounds.min.x + bounds.max.x) * 0.5,
        (bounds.min.y + bounds.max.y) * 0.5,
        (bounds.min.z + bounds.max.z) * 0.5,
    )
}

fn aabb_center_extents(center: Vec3, extents: Vec3) -> Aabb {
    Aabb {
        min: Vec3::new(center.x - extents.x, center.y - extents.y, center.z - extents.z),
        max: Vec3::new(center.x + extents.x, center.y + extents.y, center.z + extents.z),
    }
}

fn aabb_expand(bounds: &mut Aabb, other: &Aabb) {
    bounds.min = bounds.min.component_min(other.min);
    bounds.max = bounds.max.component_max(other.max);
}

fn aabb_intersects(a: &Aabb, b: &Aabb) -> bool {
    a.min.x <= b.max.x
        && a.max.x >= b.min.x
        && a.min.y <= b.max.y
        && a.max.y >= b.min.y
        && a.min.z <= b.max.z
        && a.max.z >= b.min.z
}

// ---------------------------------------------------------------------------
// Stable actor identity
// ---------------------------------------------------------------------------

/// 128-bit identity derived from the world name, actor name, and source
/// cell. Stable across runs, machines, and directory layouts; it is the
/// key of the one-file-per-actor store and of the world manifest.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct ActorGuid {
    pub high: u64,
    pub low: u64,
}
impl ActorGuid {
    pub fn valid(&self) -> bool {
        (self.high | self.low) != 0
    }
    /// 32 lowercase hex characters, high word first.
    pub fn to_hex(&self) -> String {
        format!("{:016x}{:016x}", self.high, self.low)
    }
    pub fn from_hex(text: &str) -> Option<Self> {
        if text.len() != 32 {
            return None;
        }
        let mut guid = ActorGuid::default();
        for (index, character) in text.chars().enumerate() {
            let value = character.to_digit(16)? as u64;
            if index < 16 {
                guid.high = (guid.high << 4) | value;
            } else {
                guid.low = (guid.low << 4) | value;
            }
        }
        if guid.valid() {
            Some(guid)
        } else {
            None
        }
    }
}

impl Hash for ActorGuid {
    fn hash<H: Hasher>(&self, state: &mut H) {
        // Same mixing as the C++ ActorGuidHash, folded into one u64 write.
        let mut hash = self.high
            ^ (self.low
                .wrapping_add(0x9e37_79b9_7f4a_7c15)
                .wrapping_add(self.high << 6)
                .wrapping_add(self.high >> 2));
        hash ^= hash >> 33;
        hash = hash.wrapping_mul(0xff51_afd7_ed55_8ccd);
        hash ^= hash >> 33;
        state.write_u64(hash);
    }
}

fn fnv1a64(text: &str, seed: u64) -> u64 {
    let mut hash = seed;
    for &byte in text.as_bytes() {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x100_0000_01b3);
    }
    hash
}

/// FNV-1a over the canonical tuple "world\0actor\0x\0z" with two
/// independent seeds filling the two words, so a 64-bit collision does
/// not immediately alias the 128-bit identity. The identity is
/// content-addressed, which makes it stable across machines and
/// directory layouts — and also makes two authored actors that share a
/// name and a cell collide. A nonzero `collision_salt` folds a
/// disambiguator into the hashed tuple for colliding entries only, so
/// every non-colliding identity keeps its exact canonical bytes.
pub fn make_actor_guid(
    world_name: &str,
    actor_name: &str,
    cell: CellCoord,
    collision_salt: u64,
) -> ActorGuid {
    let mut canonical = String::with_capacity(world_name.len() + actor_name.len() + 32);
    canonical.push_str(world_name);
    canonical.push('\0');
    canonical.push_str(actor_name);
    canonical.push('\0');
    canonical.push_str(&cell.x.to_string());
    canonical.push('\0');
    canonical.push_str(&cell.z.to_string());
    if collision_salt != 0 {
        canonical.push('\0');
        canonical.push_str(&collision_salt.to_string());
    }
    let mut guid = ActorGuid {
        high: fnv1a64(&canonical, 0xcbf2_9ce4_8422_2325),
        low: fnv1a64(&canonical, 0x8422_2325_cbf2_9ce4),
    };
    if !guid.valid() {
        // The all-zero sentinel must never be a live identity.
        guid.low = 1;
    }
    guid
}

// ---------------------------------------------------------------------------
// Data layers
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DataLayerPolicy {
    /// Streamed with the normal load radius and hidden when the layer is off.
    #[default]
    Runtime = 0,
    /// Cells containing an actor of this layer stay resident regardless of
    /// the viewer distance (audio beds, quest actors, sky bridges, ...).
    AlwaysLoaded = 1,
    /// Never requested by proximity; a tool or gameplay code calls request_load.
    Manual = 2,
}
impl DataLayerPolicy {
    pub fn from_u32(value: u32) -> Option<Self> {
        match value {
            0 => Some(Self::Runtime),
            1 => Some(Self::AlwaysLoaded),
            2 => Some(Self::Manual),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct DataLayerDefinition {
    pub name: String,
    pub policy: DataLayerPolicy,
    pub initially_active: bool,
    pub editor_visible: bool,
    /// Scales the runtime load radius for cells that contain this
    /// layer. Values below 1 shrink the range, values above 1 grow it.
    /// Clamped to [0.25, 4].
    pub loading_range_scale: f32,
}
impl Default for DataLayerDefinition {
    fn default() -> Self {
        Self {
            name: String::new(),
            policy: DataLayerPolicy::Runtime,
            initially_active: true,
            editor_visible: true,
            loading_range_scale: 1.0,
        }
    }
}

/// Runtime state of the authored layer table. Definitions come from the
/// world asset; activation and editor visibility are per-session toggles.
#[derive(Clone, Debug, Default)]
pub struct DataLayerRegistry {
    definitions: Vec<DataLayerDefinition>,
    index: HashMap<String, usize>,
    active: Vec<bool>,
}

impl DataLayerRegistry {
    pub fn add(&mut self, mut definition: DataLayerDefinition) -> Result<(), String> {
        if definition.name.is_empty() {
            return Err("data layer name is empty".to_string());
        }
        if definition.name.contains(['\t', '\r', '\n', ',']) {
            return Err("data layer name contains a reserved character".to_string());
        }
        definition.loading_range_scale = definition.loading_range_scale.clamp(0.25, 4.0);
        if let Some(&existing) = self.index.get(&definition.name) {
            let was_active = self.active[existing];
            let was_visible = self.definitions[existing].editor_visible;
            definition.initially_active = was_active;
            definition.editor_visible = was_visible;
            self.definitions[existing] = definition;
            return Ok(());
        }
        self.index
            .insert(definition.name.clone(), self.definitions.len());
        self.active.push(definition.initially_active);
        self.definitions.push(definition);
        Ok(())
    }

    pub fn contains(&self, name: &str) -> bool {
        self.index.contains_key(name)
    }
    pub fn find(&self, name: &str) -> Option<&DataLayerDefinition> {
        self.index.get(name).map(|&index| &self.definitions[index])
    }
    fn mutable_find(&mut self, name: &str) -> Option<&mut DataLayerDefinition> {
        self.index
            .get(name)
            .map(|&index| &mut self.definitions[index])
    }
    pub fn definitions(&self) -> &[DataLayerDefinition] {
        &self.definitions
    }
    pub fn runtime_active(&self, name: &str) -> bool {
        match self.index.get(name) {
            Some(&index) => self.active[index],
            None => true,
        }
    }
    pub fn set_runtime_active(&mut self, name: &str, active: bool) -> bool {
        match self.index.get(name) {
            Some(&index) => {
                self.active[index] = active;
                true
            }
            None => false,
        }
    }
    pub fn editor_visible(&self, name: &str) -> bool {
        match self.find(name) {
            Some(definition) => definition.editor_visible,
            None => true,
        }
    }
    pub fn set_editor_visible(&mut self, name: &str, visible: bool) -> bool {
        match self.mutable_find(name) {
            Some(definition) => {
                definition.editor_visible = visible;
                true
            }
            None => false,
        }
    }
    pub fn active_count(&self) -> usize {
        self.active.iter().filter(|&&a| a).count()
    }
    pub fn visible_count(&self) -> usize {
        self.definitions.iter().filter(|d| d.editor_visible).count()
    }
    /// Used by the loader when a document contains a layer that the
    /// current project does not define: unknown layers keep their
    /// actors visible and active instead of silently disappearing.
    pub fn is_active_or_unknown(&self, name: &str) -> bool {
        match self.index.get(name) {
            Some(&index) => self.active[index],
            None => true,
        }
    }
}

// ---------------------------------------------------------------------------
// Actor records and the world manifest
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq)]
pub struct ActorRecord {
    pub guid: ActorGuid,
    pub name: String,
    pub cell: CellCoord,
    pub bounds: Aabb,
    pub layers: Vec<String>,
    /// Opaque authoring class tag. 0 is a static mesh actor; the runtime
    /// never interprets it beyond the editor panel's counts.
    pub class_id: u32,
    /// Cooked mesh product path relative to the world's cooked content
    /// root, and an optional cooked material product name. Empty means
    /// the runtime draws the actor's unit-box proxy.
    pub mesh: String,
    /// How the identity resolved when this record was added. Canonical
    /// means the record owns "world\0name\0x\0z" verbatim; Salted means
    /// that tuple was already taken, so the host's disambiguator was
    /// folded in. A record's file name and manifest identity are
    /// derived from its guid, so this bit is the only way a tool can
    /// explain why two same-named actors did not collide without
    /// guessing. It is never written to disk.
    pub identity_resolution: IdentityResolution,
    pub material: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum IdentityResolution {
    #[default]
    Canonical = 0,
    Salted = 1,
}

impl Default for ActorRecord {
    fn default() -> Self {
        Self {
            guid: ActorGuid::default(),
            name: String::new(),
            cell: CellCoord::default(),
            bounds: Aabb::default(),
            layers: Vec::new(),
            class_id: 0,
            mesh: String::new(),
            material: String::new(),
            identity_resolution: IdentityResolution::default(),
        }
    }
}

impl ActorRecord {
    pub fn in_layer(&self, layer: &str) -> bool {
        self.layers.iter().any(|name| name == layer)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct WorldAssetConfig {
    pub name: String,
    /// The authored v1 world is 16 km square. Grid dimensions are
    /// derived: floor(world_size / cell_size) on each axis.
    pub world_size_m: f32,
    pub cell_size_m: f32,
    pub origin_x: f32,
    pub origin_z: f32,
    pub min_y: f32,
    pub max_y: f32,
}
impl Default for WorldAssetConfig {
    fn default() -> Self {
        Self {
            name: "world".to_string(),
            world_size_m: 16_384.0,
            cell_size_m: 256.0,
            origin_x: 0.0,
            origin_z: 0.0,
            min_y: -1024.0,
            max_y: 1024.0,
        }
    }
}
impl WorldAssetConfig {
    pub fn grid_config(&self) -> CellGridConfig {
        CellGridConfig {
            cell_size: if self.cell_size_m > 0.0 {
                self.cell_size_m
            } else {
                256.0
            },
            cells_x: self.cells_per_axis(),
            cells_z: self.cells_per_axis(),
            origin_x: self.origin_x,
            origin_z: self.origin_z,
            min_y: self.min_y,
            max_y: self.max_y,
        }
    }
    pub fn cells_per_axis(&self) -> i32 {
        let size = if self.cell_size_m > 0.0 {
            self.cell_size_m
        } else {
            256.0
        };
        let world = if self.world_size_m > 0.0 {
            self.world_size_m
        } else {
            16_384.0
        };
        let cells = (world / size).floor() as i32;
        if cells > 0 {
            cells
        } else {
            1
        }
    }
}

/// Sentinel an identity-salt provider returns to refuse a duplicate
/// name outright.
pub const K_ACTOR_IDENTITY_COLLISION_REFUSED: u64 = u64::MAX - 1;
pub const K_ACTOR_IDENTITY_MAX_SALTS: u32 = 256;

/// The authored Mosaic asset: configuration, data layers, actor table,
/// and the spatial index used by streaming and the editor.
pub struct WorldAsset {
    config: WorldAssetConfig,
    grid: CellGrid,
    layers: DataLayerRegistry,
    actors: Vec<ActorRecord>,
    by_guid: HashMap<ActorGuid, u32>,
    by_name: HashMap<String, u32>,
    by_cell: BTreeMap<CellCoord, Vec<u32>>,
    always_loaded_cells: Vec<CellCoord>,
    identity_salt_provider: Option<Box<dyn FnMut(&str) -> u64 + Send>>,
    identity_collisions: u32,
}

impl Default for WorldAsset {
    fn default() -> Self {
        Self::new(WorldAssetConfig::default())
    }
}

impl WorldAsset {
    pub fn new(config: WorldAssetConfig) -> Self {
        let grid = CellGrid::new(config.grid_config());
        let mut asset = Self {
            config,
            grid,
            layers: DataLayerRegistry::default(),
            actors: Vec::new(),
            by_guid: HashMap::new(),
            by_name: HashMap::new(),
            by_cell: BTreeMap::new(),
            always_loaded_cells: Vec::new(),
            identity_salt_provider: None,
            identity_collisions: 0,
        };
        // A world without an authored layer table still streams: the
        // default layer makes every actor active and runtime-streamed.
        if asset.layers.definitions().is_empty() {
            let _ = asset.layers.add(DataLayerDefinition {
                name: "Default".to_string(),
                ..DataLayerDefinition::default()
            });
        }
        asset
    }

    pub fn config(&self) -> &WorldAssetConfig {
        &self.config
    }
    pub fn grid(&self) -> &CellGrid {
        &self.grid
    }
    pub fn layers(&self) -> &DataLayerRegistry {
        &self.layers
    }
    pub fn layers_mut(&mut self) -> &mut DataLayerRegistry {
        &mut self.layers
    }
    pub fn actors(&self) -> &[ActorRecord] {
        &self.actors
    }
    pub fn actor_count(&self) -> usize {
        self.actors.len()
    }

    /// Consulted only when a canonical "world\0name\0x\0z" identity is
    /// already taken. Returns a deterministic disambiguator for the
    /// incoming name, or [`K_ACTOR_IDENTITY_COLLISION_REFUSED`] to
    /// restore the strict "duplicate names are an error" contract.
    pub fn set_identity_salt_provider(&mut self, provider: Option<Box<dyn FnMut(&str) -> u64 + Send>>) {
        self.identity_salt_provider = provider;
    }

    /// Number of records whose identity had to be disambiguated.
    pub fn identity_collisions(&self) -> u32 {
        self.identity_collisions
    }

    pub fn add_actor(&mut self, mut record: ActorRecord) -> Result<(), String> {
        if record.name.is_empty() {
            return Err("actor name is empty".to_string());
        }
        if record.name.contains(['\t', '\r', '\n']) {
            return Err("actor name contains a reserved character".to_string());
        }
        // The content paths share the manifest line with everything else,
        // so they need the same rule: one tab or newline inside a mesh or
        // material path shifts every field after it.
        if record.mesh.contains(['\t', '\r', '\n']) || record.material.contains(['\t', '\r', '\n']) {
            return Err("actor content path contains a reserved character".to_string());
        }
        if !self.grid.contains(record.cell) {
            return Err("actor cell is outside the grid".to_string());
        }
        if !record.guid.valid() {
            record.guid = make_actor_guid(&self.config.name, &record.name, record.cell, 0);
        }
        if record.layers.is_empty() {
            record.layers.push("Default".to_string());
        }
        if !record.bounds.is_valid() {
            let center = self.grid.cell_center(record.cell);
            record.bounds = aabb_center_extents(center, Vec3::new(0.5, 0.5, 0.5));
        }

        // Resolve the identity BEFORE the replace branch: a record whose
        // canonical identity is already taken must be a NEW record with
        // a new identity, not a replacement of the occupier. The test is
        // the IDENTITY, not the name: two records may share a name as
        // long as their canonical tuples differ (a different cell).
        let canonical_identity = make_actor_guid(&self.config.name, &record.name, record.cell, 0);
        let identity_taken = self.by_guid.contains_key(&canonical_identity);
        if identity_taken {
            let mut salt = 0u64;
            let refused: bool;
            if let Some(provider) = self.identity_salt_provider.as_mut() {
                let name = record.name.clone();
                salt = provider(&name);
                refused = salt == K_ACTOR_IDENTITY_COLLISION_REFUSED;
            } else {
                // Host-independent fallback: the first free sequential
                // salt for this name. Bounded, so a pathological world
                // still stops and reports.
                for attempt in 1..=K_ACTOR_IDENTITY_MAX_SALTS {
                    let candidate =
                        make_actor_guid(&self.config.name, &record.name, record.cell, u64::from(attempt));
                    if !self.by_guid.contains_key(&candidate) {
                        salt = u64::from(attempt);
                        break;
                    }
                }
                refused = salt == 0;
            }
            if refused {
                return Err(format!(
                    "actor name '{}' is already used by another actor and no disambiguator was available",
                    record.name
                ));
            }
            record.guid = make_actor_guid(&self.config.name, &record.name, record.cell, salt);
            record.identity_resolution = IdentityResolution::Salted;
            self.identity_collisions += 1;
        }

        if let Some(&existing_index) = self.by_guid.get(&record.guid) {
            let existing = &mut self.actors[existing_index as usize];
            if existing.name != record.name {
                self.by_name.remove(&existing.name);
                self.by_name.insert(record.name.clone(), existing_index);
            }
            let old_cell = existing.cell;
            *existing = record;
            if old_cell != existing.cell {
                if let Some(list) = self.by_cell.get_mut(&old_cell) {
                    list.retain(|&index| index != existing_index);
                    if list.is_empty() {
                        self.by_cell.remove(&old_cell);
                    }
                }
                let new_cell = existing.cell;
                self.by_cell.entry(new_cell).or_default().push(existing_index);
            }
            self.rebuild_index();
            return Ok(());
        }

        let index = self.actors.len() as u32;
        self.by_guid.insert(record.guid, index);
        if !identity_taken {
            // A canonical record owns its name for find_actor_by_name. A
            // salted one is indexed by GUID only.
            self.by_name.entry(record.name.clone()).or_insert(index);
        }
        self.by_cell.entry(record.cell).or_default().push(index);
        self.actors.push(record);
        self.rebuild_index();
        Ok(())
    }

    pub fn remove_actor(&mut self, guid: &ActorGuid) -> bool {
        let Some(&index) = self.by_guid.get(guid) else {
            return false;
        };
        let record = self.actors[index as usize].clone();
        self.by_name.remove(&record.name);
        self.by_guid.remove(guid);
        if let Some(list) = self.by_cell.get_mut(&record.cell) {
            list.retain(|&i| i != index);
            if list.is_empty() {
                self.by_cell.remove(&record.cell);
            }
        }
        // Remove by swap-and-pop, then repair every index above the removed slot.
        self.actors.remove(index as usize);
        for value in self.by_guid.values_mut() {
            if *value > index {
                *value -= 1;
            }
        }
        for value in self.by_name.values_mut() {
            if *value > index {
                *value -= 1;
            }
        }
        for list in self.by_cell.values_mut() {
            for value in list.iter_mut() {
                if *value > index {
                    *value -= 1;
                }
            }
        }
        self.rebuild_index();
        true
    }

    pub fn find_actor(&self, guid: &ActorGuid) -> Option<&ActorRecord> {
        self.by_guid
            .get(guid)
            .map(|&index| &self.actors[index as usize])
    }
    pub fn find_actor_by_name(&self, name: &str) -> Option<&ActorRecord> {
        self.by_name
            .get(name)
            .map(|&index| &self.actors[index as usize])
    }

    pub fn actors_in_cell(&self, cell: CellCoord) -> &[u32] {
        match self.by_cell.get(&cell) {
            Some(list) => list,
            None => &[],
        }
    }
    pub fn actor_count_in_cell(&self, cell: CellCoord) -> usize {
        self.actors_in_cell(cell).len()
    }

    /// True when the cell can be streamed by proximity. A cell whose
    /// actors all belong to Manual layers is only loaded through an
    /// explicit request.
    pub fn cell_is_streamable(&self, cell: CellCoord) -> bool {
        let indices = self.actors_in_cell(cell);
        if indices.is_empty() {
            return true;
        }
        for &index in indices {
            let record = &self.actors[index as usize];
            if record.layers.is_empty() {
                return true;
            }
            for layer_name in &record.layers {
                let Some(definition) = self.layers.find(layer_name) else {
                    // Unknown layers are authored data: keep them streaming.
                    return true;
                };
                if definition.policy != DataLayerPolicy::Manual
                    && self.layers.runtime_active(layer_name)
                {
                    return true;
                }
            }
        }
        false
    }

    /// Largest loading_range_scale among active Runtime actors of the cell.
    pub fn cell_range_scale(&self, cell: CellCoord) -> f32 {
        let mut scale = 1.0f32;
        for &index in self.actors_in_cell(cell) {
            let record = &self.actors[index as usize];
            for layer_name in &record.layers {
                if let Some(definition) = self.layers.find(layer_name) {
                    if definition.policy == DataLayerPolicy::Runtime
                        && self.layers.runtime_active(layer_name)
                    {
                        scale = scale.max(definition.loading_range_scale);
                    }
                }
            }
        }
        scale
    }

    pub fn rebuild_index(&mut self) {
        // Rebuild all indexes from the actor table (by_guid/by_name/by_cell
        // are derived state; the actor vector is the source of truth).
        let mut by_guid: HashMap<ActorGuid, u32> = HashMap::with_capacity(self.actors.len());
        let mut by_name: HashMap<String, u32> = HashMap::with_capacity(self.actors.len());
        let mut by_cell: BTreeMap<CellCoord, Vec<u32>> = BTreeMap::new();
        for (index, record) in self.actors.iter().enumerate() {
            by_guid.insert(record.guid, index as u32);
            // by_name answers the canonical "the record that owns this
            // authored name" lookup: only a canonical record owns it.
            if record.identity_resolution == IdentityResolution::Canonical {
                by_name.insert(record.name.clone(), index as u32);
            }
            by_cell.entry(record.cell).or_default().push(index as u32);
        }
        self.by_guid = by_guid;
        self.by_name = by_name;
        let mut always_loaded_cells = Vec::new();
        for (cell, indices) in &by_cell {
            for &index in indices {
                let record = &self.actors[index as usize];
                let always = record.layers.iter().any(|layer_name| {
                    matches!(self.layers.find(layer_name), Some(d) if d.policy == DataLayerPolicy::AlwaysLoaded)
                        && self.layers.runtime_active(layer_name)
                });
                if always {
                    always_loaded_cells.push(*cell);
                    break;
                }
            }
        }
        self.by_cell = by_cell;
        self.always_loaded_cells = always_loaded_cells;
    }

    pub fn cells_with_always_loaded_layers(&self) -> &[CellCoord] {
        &self.always_loaded_cells
    }

    /// Deterministic demo content used by the editor panel, the
    /// headless traversal harness, and tests.
    pub fn create_demo(
        config: WorldAssetConfig,
        actors_per_cell: u32,
        seed: u64,
        mesh: &str,
        material: &str,
    ) -> Self {
        let mut asset = Self::new(config.clone());

        let mut gameplay = DataLayerDefinition::default();
        gameplay.name = "Gameplay".to_string();
        gameplay.policy = DataLayerPolicy::Runtime;
        let _ = asset.layers.add(gameplay);
        let mut audio = DataLayerDefinition::default();
        audio.name = "Audio".to_string();
        audio.policy = DataLayerPolicy::AlwaysLoaded;
        audio.editor_visible = true;
        let _ = asset.layers.add(audio);
        let mut manual = DataLayerDefinition::default();
        manual.name = "Manual".to_string();
        manual.policy = DataLayerPolicy::Manual;
        let _ = asset.layers.add(manual);

        let per_cell = actors_per_cell.max(1);
        for x in 0..asset.grid.cells_x() {
            for z in 0..asset.grid.cells_z() {
                let cell = CellCoord { x, z };
                let center = asset.grid.cell_center(cell);
                for slot in 0..per_cell {
                    let mut state = seed
                        .wrapping_add((x as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15))
                        .wrapping_add((z as u64).wrapping_mul(0xc2b2_ae3d_27d4_eb4f))
                        .wrapping_add(u64::from(slot).wrapping_mul(0x1656_67b1_9e37_79f9));
                    state ^= state >> 30;
                    state = state.wrapping_mul(0xbf58_476d_1ce4_e5b9);
                    state ^= state >> 27;
                    state = state.wrapping_mul(0x94d0_49bb_1331_11eb);
                    state ^= state >> 31;
                    let offset_x =
                        (state & 0xFFFF) as f32 / 65535.0 * 0.8 * config.cell_size_m;
                    let offset_z =
                        ((state >> 16) & 0xFFFF) as f32 / 65535.0 * 0.8 * config.cell_size_m;
                    let position = Vec3::new(
                        center.x - 0.4 * config.cell_size_m + offset_x,
                        0.0,
                        center.z - 0.4 * config.cell_size_m + offset_z,
                    );

                    let mut name = format!("{}_{}_{}", config.name, x, z);
                    if per_cell > 1 {
                        name.push_str(&format!("_{slot}"));
                    }
                    let mut record = ActorRecord {
                        name: name.clone(),
                        cell,
                        bounds: aabb_center_extents(position, Vec3::new(0.5, 0.5, 0.5)),
                        mesh: mesh.to_string(),
                        material: material.to_string(),
                        layers: vec!["Default".to_string()],
                        ..ActorRecord::default()
                    };
                    if (x + z) % 17 == 0 {
                        record.layers = vec!["Gameplay".to_string()];
                    } else if (x * 31 + z * 17) % 101 == 0 {
                        record.layers = vec!["Audio".to_string()];
                    }
                    record.guid = make_actor_guid(&config.name, &name, cell, 0);
                    let _ = asset.add_actor(record);
                }
            }
        }
        asset.rebuild_index();
        asset
    }

    /// The deterministic line-oriented manifest document for this asset.
    pub fn manifest_text(&self) -> String {
        let mut text = String::new();
        text.push_str("whale-world 1\n");
        text.push_str(&format!("name\t{}\n", manifest_field(&self.config.name)));
        text.push_str(&format!("cell_size\t{:.6}\n", self.config.cell_size_m));
        text.push_str(&format!(
            "grid\t{}\t{}\n",
            self.grid.cells_x(),
            self.grid.cells_z()
        ));
        text.push_str(&format!(
            "origin\t{:.6}\t{:.6}\n",
            self.config.origin_x, self.config.origin_z
        ));
        text.push_str(&format!(
            "vertical\t{:.6}\t{:.6}\n",
            self.config.min_y, self.config.max_y
        ));
        for layer in self.layers.definitions() {
            text.push_str(&format!(
                "layer\t{}\t{}\t{}\t{}\t{:.6}\n",
                manifest_field(&layer.name),
                layer.policy as u32,
                if layer.initially_active { 1 } else { 0 },
                if layer.editor_visible { 1 } else { 0 },
                layer.loading_range_scale
            ));
        }
        for actor in &self.actors {
            text.push_str("actor\t");
            text.push_str(&actor.guid.to_hex());
            text.push_str(&format!(
                "\t{}\t{}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{}\t{}\t{}\t{}\t{}\n",
                actor.cell.x,
                actor.cell.z,
                actor.bounds.min.x,
                actor.bounds.min.y,
                actor.bounds.min.z,
                actor.bounds.max.x,
                actor.bounds.max.y,
                actor.bounds.max.z,
                actor.class_id,
                layer_list(&actor.layers),
                manifest_field(&actor.name),
                manifest_field(&actor.mesh),
                manifest_field(&actor.material)
            ));
        }
        text
    }

    /// Saving is atomic: the document is written to a sibling .tmp and
    /// renamed into place.
    pub fn save(&self, path: &Path) -> Result<(), String> {
        crate::mosaic::write_file_atomic(path, self.manifest_text().as_bytes())
    }

    pub fn load(&mut self, path: &Path) -> Result<(), String> {
        let text = std::fs::read_to_string(path)
            .map_err(|_| format!("could not open {}", path.display()))?;
        let parsed = parse_manifest(&text)?;
        self.config = parsed.config;
        self.grid = parsed.grid;
        self.layers = parsed.layers;
        self.actors = parsed.actors;
        self.rebuild_index();
        Ok(())
    }
}

const K_WORLD_FORMAT: &str = "whale-world";
const K_WORLD_FORMAT_VERSION: u32 = 1;

fn layer_list(layers: &[String]) -> String {
    layers.join(",")
}

fn split_layers(text: &str) -> Vec<String> {
    text.split(',')
        .filter(|part| !part.is_empty())
        .map(str::to_string)
        .collect()
}

// The manifest is tab-separated with one record per line, so a
// free-text field that reaches it with a tab, CR or LF splits the
// record and shifts every field after it on reload. Fields the
// authoring API can reject are refused at insertion; the two that are
// plain strings on the asset (the world name and a data layer's name)
// are sanitised here instead.
fn manifest_field(value: &str) -> String {
    value
        .chars()
        .map(|c| if matches!(c, '\t' | '\r' | '\n') { ' ' } else { c })
        .collect()
}

fn parse_f32(text: &str) -> Option<f32> {
    // Mirrors the C++ strict decimal receiver: the whole field must be
    // one finite decimal float (Rust's parser also rejects trailing junk,
    // but accepts "inf"/"nan" spellings the manifest never writes).
    let value: f32 = text.parse().ok()?;
    if matches!(text, "inf" | "-inf" | "NaN" | "nan" | "+inf" | "infinity") {
        return None;
    }
    Some(value)
}

fn parse_i32(text: &str) -> Option<i32> {
    text.parse().ok()
}

fn parse_u32(text: &str) -> Option<u32> {
    text.parse().ok()
}

struct ParsedManifest {
    config: WorldAssetConfig,
    grid: CellGrid,
    layers: DataLayerRegistry,
    actors: Vec<ActorRecord>,
}

fn parse_manifest(text: &str) -> Result<ParsedManifest, String> {
    let mut lines = text.lines();
    let header = lines.next().ok_or("world manifest is empty")?;
    {
        let mut fields = header.split_whitespace();
        let format = fields.next().unwrap_or("");
        let version: u32 = fields.next().and_then(|v| v.parse().ok()).unwrap_or(0);
        if format != K_WORLD_FORMAT || version != K_WORLD_FORMAT_VERSION {
            return Err(format!("unsupported world manifest header '{header}'"));
        }
    }

    let mut config = WorldAssetConfig::default();
    let mut grid_config = CellGridConfig::default();
    let mut have_grid = false;
    let mut layer_definitions: Vec<DataLayerDefinition> = Vec::new();
    let mut records: Vec<ActorRecord> = Vec::new();

    for line in lines {
        if line.is_empty() {
            continue;
        }
        let fields: Vec<&str> = line.split('\t').collect();
        match fields[0] {
            "name" if fields.len() >= 2 => {
                config.name = fields[1].to_string();
            }
            "cell_size" if fields.len() >= 2 => {
                config.cell_size_m =
                    parse_f32(fields[1]).ok_or_else(|| "invalid cell size".to_string())?;
            }
            "grid" if fields.len() >= 3 => {
                grid_config.cells_x =
                    parse_i32(fields[1]).ok_or_else(|| "invalid grid dimensions".to_string())?;
                grid_config.cells_z =
                    parse_i32(fields[2]).ok_or_else(|| "invalid grid dimensions".to_string())?;
                have_grid = true;
            }
            "origin" if fields.len() >= 3 => {
                config.origin_x =
                    parse_f32(fields[1]).ok_or_else(|| "invalid world origin".to_string())?;
                config.origin_z =
                    parse_f32(fields[2]).ok_or_else(|| "invalid world origin".to_string())?;
            }
            "vertical" if fields.len() >= 3 => {
                config.min_y =
                    parse_f32(fields[1]).ok_or_else(|| "invalid vertical slab".to_string())?;
                config.max_y =
                    parse_f32(fields[2]).ok_or_else(|| "invalid vertical slab".to_string())?;
            }
            "layer" if fields.len() >= 6 => {
                let policy_value =
                    parse_u32(fields[2]).ok_or_else(|| "invalid data layer policy".to_string())?;
                let policy = DataLayerPolicy::from_u32(policy_value)
                    .ok_or_else(|| "invalid data layer policy".to_string())?;
                layer_definitions.push(DataLayerDefinition {
                    name: fields[1].to_string(),
                    policy,
                    initially_active: fields[3] == "1",
                    editor_visible: fields[4] == "1",
                    loading_range_scale: parse_f32(fields[5])
                        .ok_or_else(|| "invalid data layer range scale".to_string())?,
                });
            }
            "actor" if fields.len() >= 13 => {
                let guid =
                    ActorGuid::from_hex(fields[1]).ok_or_else(|| "invalid actor GUID".to_string())?;
                let mut record = ActorRecord {
                    guid,
                    ..ActorRecord::default()
                };
                record.cell.x = parse_i32(fields[2]).ok_or_else(|| "invalid actor record".to_string())?;
                record.cell.z = parse_i32(fields[3]).ok_or_else(|| "invalid actor record".to_string())?;
                record.bounds.min.x = parse_f32(fields[4]).ok_or_else(|| "invalid actor record".to_string())?;
                record.bounds.min.y = parse_f32(fields[5]).ok_or_else(|| "invalid actor record".to_string())?;
                record.bounds.min.z = parse_f32(fields[6]).ok_or_else(|| "invalid actor record".to_string())?;
                record.bounds.max.x = parse_f32(fields[7]).ok_or_else(|| "invalid actor record".to_string())?;
                record.bounds.max.y = parse_f32(fields[8]).ok_or_else(|| "invalid actor record".to_string())?;
                record.bounds.max.z = parse_f32(fields[9]).ok_or_else(|| "invalid actor record".to_string())?;
                record.class_id = parse_u32(fields[10]).ok_or_else(|| "invalid actor record".to_string())?;
                record.layers = split_layers(fields[11]);
                record.name = fields[12].to_string();
                // v1 manifests stop at the name; the cooked content
                // references are optional trailing fields so older
                // worlds keep loading.
                if fields.len() >= 14 {
                    record.mesh = fields[13].to_string();
                }
                if fields.len() >= 15 {
                    record.material = fields[14].to_string();
                }
                records.push(record);
            }
            _ => {
                return Err(format!("unknown world manifest line '{line}'"));
            }
        }
    }

    // The manifest is an untrusted input. Reject records that would
    // make the actor indexes disagree (a duplicate GUID or name
    // silently keeps only one owner) or that place an actor outside
    // the authored grid.
    const MAX_WORLD_CELLS_PER_AXIS: i32 = 4096;
    if !have_grid
        || grid_config.cells_x < 1
        || grid_config.cells_x > MAX_WORLD_CELLS_PER_AXIS
        || grid_config.cells_z < 1
        || grid_config.cells_z > MAX_WORLD_CELLS_PER_AXIS
    {
        return Err("world manifest grid is missing or out of range".to_string());
    }
    if !config.cell_size_m.is_finite()
        || config.cell_size_m <= 0.0
        || !config.origin_x.is_finite()
        || !config.origin_z.is_finite()
        || !config.min_y.is_finite()
        || !config.max_y.is_finite()
    {
        return Err("world manifest transform fields are invalid".to_string());
    }

    // The manifest stores cell size, origin, and the vertical slab on
    // their own lines. The parsed grid must carry them; otherwise a
    // loaded world falls back to CellGridConfig defaults and every
    // cell coordinate is wrong.
    grid_config.cell_size = config.cell_size_m;
    grid_config.origin_x = config.origin_x;
    grid_config.origin_z = config.origin_z;
    grid_config.min_y = config.min_y;
    grid_config.max_y = config.max_y;

    let layout = CellGrid::new(grid_config.clone());
    let mut layer_names: HashSet<String> = HashSet::new();
    for definition in &layer_definitions {
        if definition.name.is_empty() || !layer_names.insert(definition.name.clone()) {
            return Err("world manifest has an empty or duplicate data layer".to_string());
        }
    }
    let mut actor_guids: HashSet<ActorGuid> = HashSet::new();
    let mut actor_names: HashSet<String> = HashSet::new();
    for record in &records {
        if record.name.is_empty() || record.name.contains(['\t', '\r', '\n']) {
            return Err("world manifest actor name is invalid".to_string());
        }
        if !actor_guids.insert(record.guid) {
            return Err("world manifest has a duplicate actor GUID".to_string());
        }
        if !actor_names.insert(record.name.clone()) {
            return Err(format!(
                "world manifest has a duplicate actor name '{}'",
                record.name
            ));
        }
        if !layout.contains(record.cell) {
            return Err(format!(
                "world manifest actor '{}' is outside the grid",
                record.name
            ));
        }
        if !record.bounds.is_valid() {
            return Err(format!(
                "world manifest actor '{}' has invalid bounds",
                record.name
            ));
        }
        if record.layers.is_empty() {
            return Err(format!(
                "world manifest actor '{}' has no data layer",
                record.name
            ));
        }
    }

    // Keep the manifest's explicit grid even when cell size * count
    // leaves a fractional remainder (the authored world may be rounded
    // down).
    config.world_size_m = grid_config.cells_x as f32 * config.cell_size_m;

    let mut layers = DataLayerRegistry::default();
    if layer_definitions.is_empty() {
        let _ = layers.add(DataLayerDefinition {
            name: "Default".to_string(),
            ..DataLayerDefinition::default()
        });
    } else {
        for definition in layer_definitions {
            if layers.contains(&definition.name) {
                let _ = layers.set_runtime_active(&definition.name, definition.initially_active);
                let _ = layers.set_editor_visible(&definition.name, definition.editor_visible);
            } else {
                let _ = layers.add(definition);
            }
        }
    }

    Ok(ParsedManifest {
        config,
        grid: layout,
        layers,
        actors: records,
    })
}

// ---------------------------------------------------------------------------
// One-file-per-actor store
// ---------------------------------------------------------------------------

/// A streaming source that reads and writes one WHLS document per
/// actor. Reads are performed on Mosaic worker threads, so the source
/// takes a mutex; the manifest is owned by the caller (WorldAsset) and
/// is updated by write() on the main thread.
///
/// Adaptation from the C++ lane: actor documents carry no embedded
/// metadata extension in WHLS, so an actor file's identity is its file
/// name (the record GUID hex) rather than an embedded guid check.
pub struct ActorFileCellSource {
    root: PathBuf,
    asset: std::sync::Arc<Mutex<WorldAsset>>,
    mutex: Mutex<()>,
}

impl ActorFileCellSource {
    pub fn new(root: PathBuf, asset: std::sync::Arc<Mutex<WorldAsset>>) -> Self {
        Self {
            root,
            asset,
            mutex: Mutex::new(()),
        }
    }

    pub fn actors_directory(&self) -> PathBuf {
        self.root.join("actors")
    }
    pub fn actor_path(&self, guid: &ActorGuid) -> PathBuf {
        self.actors_directory()
            .join(format!("{}.whalescene", guid.to_hex()))
    }
    pub fn manifest_path(&self) -> PathBuf {
        self.root.join("world.whaleworld")
    }

    /// Writes the demo asset's actors as individual files. Existing
    /// files are replaced. Returns the number of actor files written.
    pub fn write_demo_world(root: &Path, asset: &mut WorldAsset) -> Result<usize, String> {
        let actors_dir = root.join("actors");
        std::fs::create_dir_all(&actors_dir)
            .map_err(|e| format!("could not create {}: {e}", actors_dir.display()))?;
        let mut written = 0usize;
        for record in asset.actors().to_vec() {
            let mut document = Scene::new();
            let entity = document.create_with_transform();
            document.add_component(entity, NameComponent::new(record.name.clone()));
            document.set_local_transform(
                entity,
                crate::math::Transform {
                    position: aabb_center(&record.bounds),
                    rotation: crate::math::Quat::identity(),
                    scale: Vec3::one(),
                },
            );
            let bytes = save_filtered(&document, &[entity]);
            let path = actors_dir.join(format!("{}.whalescene", record.guid.to_hex()));
            crate::mosaic::write_file_atomic(&path, &bytes)?;
            written += 1;
        }
        asset.save(&root.join("world.whaleworld"))?;
        Ok(written)
    }
}

fn transform_bounds_of(scene: &Scene, entity: crate::entity::Entity) -> Aabb {
    let mut bounds = aabb_center_extents(Vec3::zero(), Vec3::new(0.5, 0.5, 0.5));
    if let Some(transform) = scene.get::<TransformComponent>(entity) {
        bounds = aabb_center_extents(transform.local.position, Vec3::new(0.5, 0.5, 0.5));
    }
    bounds
}

impl CellSource for ActorFileCellSource {
    fn read(&self, cell: CellCoord) -> CellReadResult {
        let _guard = self.mutex.lock().expect("actor file source mutex poisoned");
        let indices = {
            let asset = self.asset.lock().expect("world asset mutex poisoned");
            asset.actors_in_cell(cell).to_vec()
        };
        if indices.is_empty() {
            return CellReadResult::missing();
        }
        let records: Vec<ActorRecord> = {
            let asset = self.asset.lock().expect("world asset mutex poisoned");
            indices
                .iter()
                .map(|&index| asset.actors()[index as usize].clone())
                .collect()
        };
        let mut combined = Scene::new();
        for record in &records {
            let path = self.actor_path(&record.guid);
            let bytes = match std::fs::read(&path) {
                Ok(bytes) => bytes,
                Err(_) => {
                    // A manifest entry without a payload is an authoring
                    // error, not an empty actor: fail the cell so the
                    // editor can report it.
                    return CellReadResult::error(format!("could not open {}", path.display()));
                }
            };
            let Some(doc) = parse_document(&bytes) else {
                return CellReadResult::error(format!(
                    "actor '{}' rejected: invalid scene document",
                    record.name
                ));
            };
            if !build_into(&mut combined, &doc) {
                return CellReadResult::error(format!(
                    "actor '{}' rejected: invalid scene document",
                    record.name
                ));
            }
        }
        // Producers write one document per cell to the Mosaic commit
        // path; combining here keeps the streaming core format-agnostic.
        CellReadResult::ok(save_scene(&combined))
    }

    fn write(&self, cell: CellCoord, bytes: &[u8]) -> Result<(), String> {
        let _guard = self.mutex.lock().expect("actor file source mutex poisoned");
        let mut document = Scene::new();
        let Some(doc) = parse_document(bytes) else {
            return Err("invalid scene document".to_string());
        };
        if !build_into(&mut document, &doc) {
            return Err("invalid scene document".to_string());
        }

        // Snapshot the previous membership; records removed by this
        // write have their payloads deleted so the directory always
        // matches the manifest.
        let previous: Vec<ActorRecord> = {
            let asset = self.asset.lock().expect("world asset mutex poisoned");
            asset
                .actors_in_cell(cell)
                .iter()
                .map(|&index| asset.actors()[index as usize].clone())
                .collect()
        };

        let mut current: Vec<ActorRecord> = Vec::new();
        for entity in document.entities() {
            let Some(name) = document.get::<NameComponent>(entity) else {
                return Err("one-file-per-actor write rejected an unnamed actor".to_string());
            };
            if name.name.is_empty() {
                return Err("one-file-per-actor write rejected an unnamed actor".to_string());
            }
            let mut record = match previous.iter().find(|r| r.name == name.name) {
                Some(existing) => existing.clone(),
                None => {
                    let mut fresh = ActorRecord::default();
                    fresh.name = name.name.clone();
                    fresh.cell = cell;
                    fresh.layers = vec!["Default".to_string()];
                    {
                        let asset = self.asset.lock().expect("world asset mutex poisoned");
                        fresh.guid = make_actor_guid(&asset.config.name, &fresh.name, cell, 0);
                    }
                    fresh
                }
            };
            record.cell = cell;
            record.bounds = transform_bounds_of(&document, entity);
            current.push(record);
        }

        for record in &current {
            let source = document
                .entities()
                .into_iter()
                .find(|&entity| {
                    document
                        .get::<NameComponent>(entity)
                        .map(|name| name.name == record.name)
                        .unwrap_or(false)
                })
                .ok_or_else(|| format!("one-file-per-actor write lost actor '{}'", record.name))?;
            let actor_bytes = save_filtered(&document, &[source]);
            crate::mosaic::write_file_atomic(&self.actor_path(&record.guid), &actor_bytes)?;
        }

        for old in &previous {
            if !current.iter().any(|record| record.guid == old.guid) {
                let _ = std::fs::remove_file(self.actor_path(&old.guid));
                let mut asset = self.asset.lock().expect("world asset mutex poisoned");
                asset.remove_actor(&old.guid);
            }
        }

        {
            let mut asset = self.asset.lock().expect("world asset mutex poisoned");
            for record in current {
                if asset.find_actor(&record.guid).is_none() {
                    let _ = asset.add_actor(record);
                }
            }
            let manifest_path = self.manifest_path();
            asset.save(&manifest_path)?;
        }
        Ok(())
    }

    fn name(&self) -> &str {
        "ofpa"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guid_roundtrip_and_stability() {
        let cell = CellCoord { x: 3, z: -2 };
        let guid = make_actor_guid("world", "jaw_open", cell, 0);
        assert!(guid.valid());
        assert_eq!(guid.to_hex().len(), 32);
        assert_eq!(ActorGuid::from_hex(&guid.to_hex()), Some(guid));
        assert_eq!(guid, make_actor_guid("world", "jaw_open", cell, 0));
        assert_ne!(guid, make_actor_guid("world", "jaw_open", cell, 1));
        assert_eq!(ActorGuid::from_hex("zz"), None);
        assert_eq!(ActorGuid::from_hex(&"0".repeat(32)), None);
    }

    #[test]
    fn layer_registry_replace_preserves_toggles() {
        let mut layers = DataLayerRegistry::default();
        let mut definition = DataLayerDefinition::default();
        definition.name = "Audio".to_string();
        assert!(layers.add(definition).is_ok());
        assert!(layers.set_runtime_active("Audio", false));
        let mut replacement = DataLayerDefinition::default();
        replacement.name = "Audio".to_string();
        replacement.policy = DataLayerPolicy::AlwaysLoaded;
        assert!(layers.add(replacement).is_ok());
        assert!(!layers.runtime_active("Audio"));
        assert!(layers.runtime_active("Unknown"));
        assert_eq!(layers.active_count(), 0);
    }

    #[test]
    fn world_asset_manifest_roundtrip_and_demo() {
        let config = WorldAssetConfig {
            name: "demo".to_string(),
            world_size_m: 1024.0,
            cell_size_m: 256.0,
            ..WorldAssetConfig::default()
        };
        let mut asset = WorldAsset::create_demo(config, 1, 0x5eed_1234, "", "");
        assert_eq!(asset.actor_count(), 16);
        let text = asset.manifest_text();
        assert!(text.starts_with("whale-world 1\n"));
        assert!(text.contains("layer\tAudio\t1\t"));

        let dir = std::env::temp_dir().join("whale_world_asset_test");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("test dir");
        let path = dir.join("world.whaleworld");
        asset.save(&path).expect("save manifest");

        let mut loaded = WorldAsset::default();
        loaded.load(&path).expect("load manifest");
        assert_eq!(loaded.config.name, "demo");
        assert_eq!(loaded.actor_count(), 16);
        assert_eq!(loaded.grid().cells_x(), 4);
        assert!(loaded.find_actor_by_name("demo_0_0").is_some());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn duplicate_actor_identity_salts() {
        let config = WorldAssetConfig {
            name: "dup".to_string(),
            world_size_m: 512.0,
            cell_size_m: 256.0,
            ..WorldAssetConfig::default()
        };
        let mut asset = WorldAsset::new(config);
        let cell = CellCoord { x: 0, z: 0 };
        let mut first = ActorRecord::default();
        first.name = "same".to_string();
        first.cell = cell;
        let _ = asset.add_actor(first);
        let mut second = ActorRecord::default();
        second.name = "same".to_string();
        second.cell = cell;
        assert!(asset.add_actor(second).is_ok());
        assert_eq!(asset.actor_count(), 2);
        assert_eq!(asset.identity_collisions(), 1);
        // The canonical record still owns the name lookup.
        assert_eq!(
            asset.find_actor_by_name("same").unwrap().identity_resolution,
            IdentityResolution::Canonical
        );
    }
}
