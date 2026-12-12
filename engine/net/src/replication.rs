//! Server replication: NetId allocation, quantized entity state, per-client
//! acked baselines, snapshot chunking under a byte budget, plus the
//! priority / send-rate / bandwidth / dormancy policies that feed it.
//! Ported from `NetReplication.h/.cpp`, `NetPriority.*`, `NetSendRate.h`,
//! `NetBandwidth.h` and `NetDormancy.*` (spatial interest in `interest.rs`).

use std::collections::{BTreeMap, HashMap, HashSet};

use crate::bitstream::{BitReader, BitWriter};
use crate::interest::{
    InterestCullTracker, InterestEntity, InterestSettings, InterestView, interest_query_bruteforce,
};
use crate::types::{NetId, Quat, Vec3, kDefaultSnapshotPayload, kPacketHeaderSize};

pub const kPositionQuantum: f32 = 1.0 / 1024.0;
pub const kRotationQuantum: f32 = 1.0 / 32767.0;
pub const kVelocityQuantum: f32 = 1.0 / 256.0;
pub const kHealthQuantum: f32 = 1.0 / 65535.0;

const RECORD_SPAWN: u8 = 0;
const RECORD_UPDATE: u8 = 1;
const RECORD_DESPAWN: u8 = 2;
const SNAPSHOT_HEADER_BYTES: usize = 19;
const MIN_SNAPSHOT_PAYLOAD: usize = SNAPSHOT_HEADER_BYTES + 128;
const MAX_SNAPSHOT_PAYLOAD: usize = 4096;
const BASELINE_RING: usize = 32;

#[derive(Default)]
pub struct NetIdAllocator {
    next_slot: u32,
    generation: u32,
    allocated: u32,
}

impl NetIdAllocator {
    #[must_use]
    pub fn new() -> Self {
        Self {
            next_slot: 1,
            generation: 1,
            allocated: 0,
        }
    }

    pub fn allocate(&mut self) -> NetId {
        if self.next_slot > crate::types::kNetIdSlotMask {
            self.next_slot = 1;
            self.generation += 1;
            if self.generation > (1 << crate::types::kNetIdGenerationBits) - 1 {
                self.generation = 1;
            }
        }
        let id = NetId::new(self.next_slot, self.generation);
        self.next_slot += 1;
        self.allocated += 1;
        id
    }

    #[must_use]
    pub fn allocated_count(&self) -> u32 {
        self.allocated
    }
}

#[derive(Clone, Debug)]
pub struct NetEntityState {
    pub position: Vec3,
    pub rotation: Quat,
    pub scale: Vec3,
    pub velocity: Vec3,
    pub health: f32,
    pub state: u8,
    pub archetype: u32,
    pub owner: u32,
    pub user_state: u32,
}

impl Default for NetEntityState {
    fn default() -> Self {
        Self {
            position: Vec3::default(),
            rotation: Quat::identity(),
            scale: Vec3 {
                x: 1.0,
                y: 1.0,
                z: 1.0,
            },
            velocity: Vec3::default(),
            health: 1.0,
            state: 0,
            archetype: 0,
            owner: 0,
            user_state: 0,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct QuantizedEntity {
    pub position: [i32; 3],
    pub rotation: [i16; 4],
    pub scale: [i32; 3],
    pub velocity: [i16; 3],
    pub health: u16,
    pub state: u8,
    pub user_state: u32,
}

impl Default for QuantizedEntity {
    fn default() -> Self {
        Self {
            position: [0; 3],
            rotation: [0, 0, 0, 32767],
            scale: [1024, 1024, 1024],
            velocity: [0; 3],
            health: 65535,
            state: 0,
            user_state: 0,
        }
    }
}

pub const DELTA_POSITION: u8 = 1 << 0;
pub const DELTA_ROTATION: u8 = 1 << 1;
pub const DELTA_SCALE: u8 = 1 << 2;
pub const DELTA_USER_STATE: u8 = 1 << 3;
pub const DELTA_VELOCITY: u8 = 1 << 4;
pub const DELTA_HEALTH: u8 = 1 << 5;
pub const DELTA_STATE: u8 = 1 << 6;
pub const kAllEntityDeltaFields: u8 = DELTA_POSITION
    | DELTA_ROTATION
    | DELTA_SCALE
    | DELTA_USER_STATE
    | DELTA_VELOCITY
    | DELTA_HEALTH
    | DELTA_STATE;

fn quantize_length(value: f32) -> i32 {
    if !value.is_finite() {
        return 0;
    }
    (value.clamp(-2_000_000.0, 2_000_000.0) * 1024.0).round() as i32
}

fn quantize_rotation(value: f32) -> i16 {
    if !value.is_finite() {
        return 0;
    }
    (value.clamp(-1.0, 1.0) * 32767.0).round() as i16
}

fn quantize_velocity(value: f32) -> i16 {
    if !value.is_finite() {
        return 0;
    }
    (value.clamp(-127.996, 127.996) * 256.0).round() as i16
}

fn quantize_health(value: f32) -> u16 {
    if !value.is_finite() {
        return 0;
    }
    (value.clamp(0.0, 1.0) * 65535.0).round() as u16
}

#[must_use]
pub fn quantize_state(state: &NetEntityState) -> QuantizedEntity {
    let rotation = state.rotation.normalized();
    QuantizedEntity {
        position: [
            quantize_length(state.position.x),
            quantize_length(state.position.y),
            quantize_length(state.position.z),
        ],
        rotation: [
            quantize_rotation(rotation.x),
            quantize_rotation(rotation.y),
            quantize_rotation(rotation.z),
            quantize_rotation(rotation.w),
        ],
        scale: [
            quantize_length(state.scale.x),
            quantize_length(state.scale.y),
            quantize_length(state.scale.z),
        ],
        velocity: [
            quantize_velocity(state.velocity.x),
            quantize_velocity(state.velocity.y),
            quantize_velocity(state.velocity.z),
        ],
        health: quantize_health(state.health),
        state: state.state,
        user_state: state.user_state,
    }
}

#[must_use]
pub fn state_from_quantized(quantized: &QuantizedEntity) -> NetEntityState {
    let rotation = Quat {
        x: f32::from(quantized.rotation[0]) * kRotationQuantum,
        y: f32::from(quantized.rotation[1]) * kRotationQuantum,
        z: f32::from(quantized.rotation[2]) * kRotationQuantum,
        w: f32::from(quantized.rotation[3]) * kRotationQuantum,
    };
    NetEntityState {
        position: Vec3 {
            x: quantized.position[0] as f32 * kPositionQuantum,
            y: quantized.position[1] as f32 * kPositionQuantum,
            z: quantized.position[2] as f32 * kPositionQuantum,
        },
        rotation: if rotation.length_squared() > 1e-12 {
            rotation.normalized()
        } else {
            Quat::identity()
        },
        scale: Vec3 {
            x: quantized.scale[0] as f32 * kPositionQuantum,
            y: quantized.scale[1] as f32 * kPositionQuantum,
            z: quantized.scale[2] as f32 * kPositionQuantum,
        },
        velocity: Vec3 {
            x: f32::from(quantized.velocity[0]) * kVelocityQuantum,
            y: f32::from(quantized.velocity[1]) * kVelocityQuantum,
            z: f32::from(quantized.velocity[2]) * kVelocityQuantum,
        },
        health: f32::from(quantized.health) * kHealthQuantum,
        state: quantized.state,
        archetype: 0,
        owner: 0,
        user_state: quantized.user_state,
    }
}

fn diff_mask(current: &QuantizedEntity, baseline: &QuantizedEntity) -> u8 {
    let mut mask = 0u8;
    if current.position != baseline.position {
        mask |= DELTA_POSITION;
    }
    if current.rotation != baseline.rotation {
        mask |= DELTA_ROTATION;
    }
    if current.scale != baseline.scale {
        mask |= DELTA_SCALE;
    }
    if current.user_state != baseline.user_state {
        mask |= DELTA_USER_STATE;
    }
    if current.velocity != baseline.velocity {
        mask |= DELTA_VELOCITY;
    }
    if current.health != baseline.health {
        mask |= DELTA_HEALTH;
    }
    if current.state != baseline.state {
        mask |= DELTA_STATE;
    }
    mask
}

fn write_fields(writer: &mut BitWriter, quantized: &QuantizedEntity, mask: u8) {
    if mask & DELTA_POSITION != 0 {
        for value in quantized.position {
            writer.write_i32(value);
        }
    }
    if mask & DELTA_ROTATION != 0 {
        for value in quantized.rotation {
            writer.write_i16(value);
        }
    }
    if mask & DELTA_SCALE != 0 {
        for value in quantized.scale {
            writer.write_i32(value);
        }
    }
    if mask & DELTA_USER_STATE != 0 {
        writer.write_u32(quantized.user_state);
    }
    if mask & DELTA_VELOCITY != 0 {
        for value in quantized.velocity {
            writer.write_i16(value);
        }
    }
    if mask & DELTA_HEALTH != 0 {
        writer.write_u16(quantized.health);
    }
    if mask & DELTA_STATE != 0 {
        writer.write_u8(quantized.state);
    }
}

fn read_fields(reader: &mut BitReader, quantized: &mut QuantizedEntity, mask: u8) -> bool {
    if mask & DELTA_POSITION != 0 {
        for value in &mut quantized.position {
            let Some(read) = reader.read_i32() else {
                return false;
            };
            *value = read;
        }
    }
    if mask & DELTA_ROTATION != 0 {
        for value in &mut quantized.rotation {
            let Some(read) = reader.read_i16() else {
                return false;
            };
            *value = read;
        }
    }
    if mask & DELTA_SCALE != 0 {
        for value in &mut quantized.scale {
            let Some(read) = reader.read_i32() else {
                return false;
            };
            *value = read;
        }
    }
    if mask & DELTA_USER_STATE != 0 {
        let Some(read) = reader.read_u32() else {
            return false;
        };
        quantized.user_state = read;
    }
    if mask & DELTA_VELOCITY != 0 {
        for value in &mut quantized.velocity {
            let Some(read) = reader.read_i16() else {
                return false;
            };
            *value = read;
        }
    }
    if mask & DELTA_HEALTH != 0 {
        let Some(read) = reader.read_u16() else {
            return false;
        };
        quantized.health = read;
    }
    if mask & DELTA_STATE != 0 {
        let Some(read) = reader.read_u8() else {
            return false;
        };
        quantized.state = read;
    }
    true
}

fn update_payload_size(mask: u8) -> usize {
    let mut size = 1usize;
    if mask & DELTA_POSITION != 0 {
        size += 12;
    }
    if mask & DELTA_ROTATION != 0 {
        size += 8;
    }
    if mask & DELTA_SCALE != 0 {
        size += 12;
    }
    if mask & DELTA_USER_STATE != 0 {
        size += 4;
    }
    if mask & DELTA_VELOCITY != 0 {
        size += 6;
    }
    if mask & DELTA_HEALTH != 0 {
        size += 2;
    }
    if mask & DELTA_STATE != 0 {
        size += 1;
    }
    size
}

// ---- priority (NetPriority) ---------------------------------------------------

#[derive(Clone, Copy, Debug)]
pub struct PriorityWeights {
    pub base: i64,
    pub distance: i64,
    pub age: i64,
    pub gameplay: i64,
    pub always_relevant_bonus: i64,
    pub owned_bonus: i64,
}

impl Default for PriorityWeights {
    fn default() -> Self {
        Self {
            base: 0,
            distance: 200,
            age: 4,
            gameplay: 16,
            always_relevant_bonus: 1000,
            owned_bonus: 1000,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PriorityInput {
    pub id: NetId,
    pub distance: f32,
    pub age_ticks: u32,
    pub gameplay: i32,
    pub always_relevant: bool,
    pub owned: bool,
}

#[must_use]
pub fn priority_score(input: &PriorityInput, weights: &PriorityWeights) -> i64 {
    let distance_cm = (input.distance.max(0.0) * 100.0) as i64;
    let mut score = weights.base;
    score += weights.distance * 1000 / distance_cm.max(1);
    score += weights.age * i64::from(input.age_ticks);
    score += weights.gameplay * i64::from(input.gameplay);
    if input.always_relevant {
        score += weights.always_relevant_bonus;
    }
    if input.owned {
        score += weights.owned_bonus;
    }
    score
}

#[must_use]
pub fn prioritize(inputs: &[PriorityInput], weights: &PriorityWeights) -> Vec<(NetId, i64)> {
    let mut ordered: Vec<(NetId, i64)> = inputs
        .iter()
        .map(|input| (input.id, priority_score(input, weights)))
        .collect();
    ordered.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.pack().cmp(&b.0.pack())));
    ordered
}

// ---- send rate (NetSendRate) ---------------------------------------------------

#[derive(Clone, Copy, Debug)]
pub struct SendRateLadder {
    pub near_distance: f32,
    pub mid_distance: f32,
    pub near_interval: u32,
    pub mid_interval: u32,
    pub far_interval: u32,
    pub min_interval: u32,
    pub max_interval: u32,
}

impl Default for SendRateLadder {
    fn default() -> Self {
        Self {
            near_distance: 25.0,
            mid_distance: 60.0,
            near_interval: 1,
            mid_interval: 2,
            far_interval: 4,
            min_interval: 1,
            max_interval: 16,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SendBucket {
    Near,
    Mid,
    Far,
}

#[must_use]
pub fn send_bucket(distance: f32, ladder: &SendRateLadder) -> SendBucket {
    if distance < ladder.near_distance {
        SendBucket::Near
    } else if distance < ladder.mid_distance {
        SendBucket::Mid
    } else {
        SendBucket::Far
    }
}

#[must_use]
pub fn send_interval(bucket: SendBucket, ladder: &SendRateLadder) -> u32 {
    let raw = match bucket {
        SendBucket::Near => ladder.near_interval,
        SendBucket::Mid => ladder.mid_interval,
        SendBucket::Far => ladder.far_interval,
    };
    raw.clamp(ladder.min_interval.max(1), ladder.max_interval.max(1))
}

#[must_use]
pub fn send_due(id: NetId, tick: u64, interval: u32) -> bool {
    let interval = u64::from(interval.max(1));
    (tick + u64::from(id.pack())) % interval == 0
}

// ---- bandwidth (NetBandwidth) --------------------------------------------------

#[derive(Clone, Copy, Debug)]
pub struct BandwidthSettings {
    pub bytes_per_second: u32,
    pub snapshot_hz: u32,
    pub max_snapshot_payload: u32,
    pub gameplay_proportion: f64,
    pub idle_proportion: f64,
}

impl Default for BandwidthSettings {
    fn default() -> Self {
        Self {
            bytes_per_second: 0,
            snapshot_hz: crate::types::kSnapshotHz,
            max_snapshot_payload: kDefaultSnapshotPayload as u32,
            gameplay_proportion: 1.0,
            idle_proportion: -1.0,
        }
    }
}

#[must_use]
pub fn normalized_proportion(value: f64, fallback: f64) -> f64 {
    let resolved = if value.is_finite() { value } else { fallback };
    resolved.clamp(0.0, 1.0)
}

impl BandwidthSettings {
    #[must_use]
    pub fn active_proportion(&self, idle_gameplay: bool) -> f64 {
        if idle_gameplay && self.idle_proportion.is_finite() && self.idle_proportion >= 0.0 {
            normalized_proportion(self.idle_proportion, 1.0)
        } else {
            normalized_proportion(self.gameplay_proportion, 1.0)
        }
    }

    #[must_use]
    pub fn bytes_per_tick(&self) -> u32 {
        if self.bytes_per_second == 0 {
            return 0;
        }
        let hz = if self.snapshot_hz == 0 {
            crate::types::kSnapshotHz
        } else {
            self.snapshot_hz
        };
        (self.bytes_per_second / hz).max(1)
    }
}

#[derive(Default)]
pub struct BandwidthBudget {
    pub settings: BandwidthSettings,
    used: HashMap<u32, u32>,
    total: HashMap<u32, u64>,
}

impl BandwidthBudget {
    #[must_use]
    pub fn new(settings: BandwidthSettings) -> Self {
        Self {
            settings,
            used: HashMap::new(),
            total: HashMap::new(),
        }
    }

    pub fn configure(&mut self, settings: BandwidthSettings) {
        self.settings = settings;
        self.used.clear();
        self.total.clear();
    }

    pub fn begin_tick(&mut self, client_id: u32) {
        self.used.insert(client_id, 0);
    }

    #[must_use]
    pub fn unlimited(&self) -> bool {
        self.settings.bytes_per_second == 0
    }

    #[must_use]
    pub fn limit(&self) -> u32 {
        self.settings.bytes_per_tick()
    }

    #[must_use]
    pub fn max_payload(&self) -> u32 {
        self.settings.max_snapshot_payload
    }

    #[must_use]
    pub fn used(&self, client_id: u32) -> u32 {
        self.used.get(&client_id).copied().unwrap_or(0)
    }

    #[must_use]
    pub fn remaining(&self, client_id: u32) -> u32 {
        if self.unlimited() {
            return u32::MAX;
        }
        self.limit().saturating_sub(self.used(client_id))
    }

    pub fn consume(&mut self, client_id: u32, bytes: u32) -> bool {
        *self.total.entry(client_id).or_insert(0) += u64::from(bytes);
        if self.unlimited() {
            return true;
        }
        let used = self.used(client_id);
        if used + bytes > self.limit() {
            return false;
        }
        self.used.insert(client_id, used + bytes);
        true
    }

    pub fn remove_client(&mut self, client_id: u32) {
        self.used.remove(&client_id);
        self.total.remove(&client_id);
    }
}

// ---- dormancy (NetDormancy, core path) ----------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum DormancyState {
    #[default]
    Awake,
    GoingDormant,
    Dormant,
}

#[derive(Default)]
struct DormancyEntry {
    state: DormancyState,
    changed_tick: u32,
    pending: Option<DormancyState>,
}

#[derive(Default)]
pub struct DormancyTracker {
    entries: HashMap<NetId, DormancyEntry>,
    wakes: HashMap<(u32, NetId), bool>, // pending -> full delta owed once acked
}

impl DormancyTracker {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add(&mut self, id: NetId) {
        self.entries.entry(id).or_default();
    }

    pub fn remove(&mut self, id: NetId) {
        self.entries.remove(&id);
        self.wakes.retain(|(_, entity), _| *entity != id);
    }

    pub fn clear(&mut self) {
        self.entries.clear();
        self.wakes.clear();
    }

    pub fn request_dormant(&mut self, id: NetId, _tick: u32) {
        if let Some(entry) = self.entries.get_mut(&id) {
            entry.pending = Some(DormancyState::Dormant);
        }
    }

    pub fn request_awake(&mut self, id: NetId, _tick: u32) {
        if let Some(entry) = self.entries.get_mut(&id) {
            entry.pending = Some(DormancyState::Awake);
        }
    }

    pub fn begin_tick(&mut self, tick: u32) {
        for entry in self.entries.values_mut() {
            match entry.pending {
                Some(DormancyState::Awake) => {
                    entry.state = DormancyState::Awake;
                    entry.changed_tick = tick;
                    entry.pending = None;
                }
                Some(DormancyState::Dormant) => match entry.state {
                    DormancyState::Awake => {
                        entry.state = DormancyState::GoingDormant;
                        entry.changed_tick = tick;
                    }
                    DormancyState::GoingDormant => {
                        entry.state = DormancyState::Dormant;
                        entry.changed_tick = tick;
                        entry.pending = None;
                    }
                    DormancyState::Dormant => entry.pending = None,
                },
                Some(DormancyState::GoingDormant) | None => {}
            }
        }
    }

    #[must_use]
    pub fn state(&self, id: NetId) -> DormancyState {
        self.entries
            .get(&id)
            .map_or(DormancyState::Awake, |entry| entry.state)
    }

    #[must_use]
    pub fn is_dormant(&self, id: NetId) -> bool {
        self.state(id) == DormancyState::Dormant
    }

    #[must_use]
    pub fn replicates(&self, id: NetId) -> bool {
        self.state(id) != DormancyState::Dormant
    }

    #[must_use]
    pub fn changed_tick(&self, id: NetId) -> u32 {
        self.entries.get(&id).map_or(0, |entry| entry.changed_tick)
    }

    pub fn queue_wake(&mut self, client_id: u32, id: NetId) {
        self.wakes.entry((client_id, id)).or_insert(false);
    }

    #[must_use]
    pub fn wake_pending(&self, client_id: u32, id: NetId) -> bool {
        self.wakes.contains_key(&(client_id, id))
    }

    #[must_use]
    pub fn pending_wakes(&self, client_id: u32) -> Vec<NetId> {
        let mut out: Vec<NetId> = self
            .wakes
            .keys()
            .filter(|(client, _)| *client == client_id)
            .map(|(_, entity)| *entity)
            .collect();
        out.sort_by_key(|id| id.pack());
        out
    }

    pub fn acknowledge_wake(&mut self, client_id: u32, id: NetId) {
        // Acked wake: the next snapshot must carry a full delta once.
        self.wakes.insert((client_id, id), true);
    }

    #[must_use]
    pub fn has_full_delta(&self, client_id: u32, id: NetId) -> bool {
        self.wakes.get(&(client_id, id)).copied().unwrap_or(false)
    }

    pub fn take_full_delta(&mut self, client_id: u32, id: NetId) -> bool {
        let owed = self.has_full_delta(client_id, id);
        if owed {
            self.wakes.remove(&(client_id, id));
        }
        owed
    }

    pub fn remove_client(&mut self, client_id: u32) {
        self.wakes.retain(|(client, _), _| *client != client_id);
    }

    /// Wake helper used by the server when an entity transitions to Awake:
    /// queue a reliable wake for every client that already knows it.
    pub fn wake_entity(&mut self, id: NetId, known_clients: &[u32]) {
        for client in known_clients {
            self.queue_wake(*client, id);
        }
    }
}

// ---- replication server ---------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TeamRelevance {
    All,
    SameTeam,
    DifferentTeam,
}

struct ClientState {
    acked_tick: u32,
    ring: Vec<HashMap<NetId, QuantizedEntity>>,
    ring_tick: Vec<u32>,
    known: HashSet<NetId>,
    last_sent_tick: HashMap<NetId, u32>,
    view: InterestView,
    player_id: u32,
    team_id: u32,
}

impl ClientState {
    fn new() -> Self {
        Self {
            acked_tick: u32::MAX,
            ring: vec![HashMap::new(); BASELINE_RING],
            ring_tick: vec![u32::MAX; BASELINE_RING],
            known: HashSet::new(),
            last_sent_tick: HashMap::new(),
            view: InterestView::default(),
            player_id: 0,
            team_id: 0,
        }
    }

    fn baseline_for(&self) -> Option<&HashMap<NetId, QuantizedEntity>> {
        if self.acked_tick == u32::MAX {
            return None;
        }
        let slot = (self.acked_tick as usize) % BASELINE_RING;
        if self.ring_tick[slot] != self.acked_tick {
            return None;
        }
        Some(&self.ring[slot])
    }
}

impl Default for ClientState {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Debug)]
enum SnapshotRecordKind {
    Spawn { archetype: u32, owner: u32 },
    Update { mask: u8 },
    Despawn,
}

#[derive(Clone, Debug)]
struct SnapshotRecord {
    kind: SnapshotRecordKind,
    id: NetId,
    quantized: QuantizedEntity,
    force_full: bool,
}

pub struct ReplicationServer {
    schema_hash: u32,
    max_payload: usize,
    allocator: NetIdAllocator,
    entities: BTreeMap<NetId, NetEntityState>,
    clients: HashMap<u32, ClientState>,
    always_relevant: HashMap<NetId, bool>,
    hidden: HashMap<NetId, bool>,
    entity_team: HashMap<NetId, u32>,
    gameplay_priority: HashMap<NetId, i32>,
    pub dormancy: DormancyTracker,
    pub bandwidth: BandwidthBudget,
    pub settings: InterestSettings,
    team_relevance: TeamRelevance,
    cull_tracker: InterestCullTracker,
    pub frames_before_cull: u32,
}

impl Default for ReplicationServer {
    fn default() -> Self {
        Self::new(0, kDefaultSnapshotPayload)
    }
}

impl ReplicationServer {
    #[must_use]
    pub fn new(schema_hash: u32, max_payload: usize) -> Self {
        Self {
            schema_hash,
            max_payload: max_payload.clamp(MIN_SNAPSHOT_PAYLOAD, MAX_SNAPSHOT_PAYLOAD),
            allocator: NetIdAllocator::new(),
            entities: BTreeMap::new(),
            clients: HashMap::new(),
            always_relevant: HashMap::new(),
            hidden: HashMap::new(),
            entity_team: HashMap::new(),
            gameplay_priority: HashMap::new(),
            dormancy: DormancyTracker::new(),
            bandwidth: BandwidthBudget::default(),
            settings: InterestSettings::default(),
            team_relevance: TeamRelevance::All,
            cull_tracker: InterestCullTracker::new(0),
            frames_before_cull: 0,
        }
    }

    pub fn spawn(&mut self, state: NetEntityState) -> NetId {
        let id = self.allocator.allocate();
        self.entities.insert(id, state);
        self.dormancy.add(id);
        id
    }

    pub fn update(&mut self, id: NetId, state: NetEntityState) -> bool {
        let Some(entry) = self.entities.get_mut(&id) else {
            return false;
        };
        *entry = state;
        true
    }

    pub fn despawn(&mut self, id: NetId) -> bool {
        if self.entities.remove(&id).is_none() {
            return false;
        }
        self.always_relevant.remove(&id);
        self.hidden.remove(&id);
        self.entity_team.remove(&id);
        self.gameplay_priority.remove(&id);
        self.dormancy.remove(id);
        true
    }

    pub fn mark_dirty(&mut self, _id: NetId) {
        // Baseline diffing is the dirty mechanism in this port: a mark is
        // honoured implicitly because snapshots diff against the acked
        // baseline every build.
    }

    #[must_use]
    pub fn contains(&self, id: NetId) -> bool {
        self.entities.contains_key(&id)
    }

    #[must_use]
    pub fn find(&self, id: NetId) -> Option<&NetEntityState> {
        self.entities.get(&id)
    }

    #[must_use]
    pub fn entity_count(&self) -> usize {
        self.entities.len()
    }

    pub fn add_client(&mut self, client_id: u32) {
        self.clients.entry(client_id).or_default();
    }

    pub fn remove_client(&mut self, client_id: u32) {
        self.clients.remove(&client_id);
        self.bandwidth.remove_client(client_id);
        self.dormancy.remove_client(client_id);
        self.cull_tracker.remove_client(client_id);
    }

    #[must_use]
    pub fn has_client(&self, client_id: u32) -> bool {
        self.clients.contains_key(&client_id)
    }

    pub fn set_client_viewpoint(&mut self, client_id: u32, view: InterestView) {
        if let Some(client) = self.clients.get_mut(&client_id) {
            client.view = view;
        }
    }

    pub fn set_client_player(&mut self, client_id: u32, player_id: u32) {
        if let Some(client) = self.clients.get_mut(&client_id) {
            client.player_id = player_id;
        }
    }

    pub fn set_client_team(&mut self, client_id: u32, team_id: u32) {
        if let Some(client) = self.clients.get_mut(&client_id) {
            client.team_id = team_id;
        }
    }

    pub fn set_always_relevant(&mut self, id: NetId, value: bool) {
        self.always_relevant.insert(id, value);
    }

    pub fn set_hidden(&mut self, id: NetId, value: bool) {
        self.hidden.insert(id, value);
    }

    pub fn set_entity_team(&mut self, id: NetId, team: u32) {
        self.entity_team.insert(id, team);
    }

    pub fn set_gameplay_priority(&mut self, id: NetId, value: i32) {
        self.gameplay_priority.insert(id, value);
    }

    pub fn set_team_relevance(&mut self, mode: TeamRelevance) {
        self.team_relevance = mode;
    }

    pub fn set_frames_before_cull(&mut self, frames: u32) {
        self.frames_before_cull = frames;
        self.cull_tracker = InterestCullTracker::new(frames);
    }

    #[must_use]
    pub fn acked_tick(&self, client_id: u32) -> u32 {
        self.clients
            .get(&client_id)
            .map_or(u32::MAX, |client| client.acked_tick)
    }

    #[must_use]
    pub fn baseline_entity_count(&self, client_id: u32, tick: u32) -> usize {
        let Some(client) = self.clients.get(&client_id) else {
            return 0;
        };
        let slot = (tick as usize) % BASELINE_RING;
        if client.ring_tick[slot] != tick {
            return 0;
        }
        client.ring[slot].len()
    }

    pub fn acknowledge(&mut self, client_id: u32, tick: u32) {
        if let Some(client) = self.clients.get_mut(&client_id) {
            if client.acked_tick == u32::MAX || tick > client.acked_tick {
                client.acked_tick = tick;
            }
        }
    }

    pub fn begin_tick(&mut self, tick: u32) {
        self.dormancy.begin_tick(tick);
    }

    fn team_relevant(&self, client: &ClientState, id: NetId) -> bool {
        if self.team_relevance == TeamRelevance::All {
            return true;
        }
        let team = self.entity_team.get(&id).copied().unwrap_or(0);
        if team == 0 || client.team_id == 0 {
            return true;
        }
        match self.team_relevance {
            TeamRelevance::All => true,
            TeamRelevance::SameTeam => team == client.team_id,
            TeamRelevance::DifferentTeam => team != client.team_id,
        }
    }

    fn entity_relevant(
        &self,
        client: &ClientState,
        id: NetId,
        state: &NetEntityState,
        relevant_set: &HashSet<NetId>,
    ) -> bool {
        if self.hidden.get(&id).copied().unwrap_or(false) {
            return false;
        }
        if !self.dormancy.replicates(id) {
            return false;
        }
        if client.player_id != 0 && state.owner == client.player_id {
            return true;
        }
        if self.always_relevant.get(&id).copied().unwrap_or(false) {
            return true;
        }
        if !self.team_relevant(client, id) {
            return false;
        }
        relevant_set.contains(&id)
    }

    pub fn build_snapshot(&mut self, client_id: u32, tick: u32) -> Vec<Vec<u8>> {
        let Some(client) = self.clients.get(&client_id) else {
            return Vec::new();
        };
        let view = client.view;
        let entities: Vec<InterestEntity> = self
            .entities
            .iter()
            .map(|(id, state)| InterestEntity {
                id: *id,
                position: state.position,
            })
            .collect();
        let spatial = interest_query_bruteforce(&entities, &view, &self.settings, &client.known);
        let spatial_set: HashSet<NetId> = spatial.into_iter().collect();
        let relevant_set = if self.frames_before_cull > 0 {
            self.cull_tracker.update(client_id, &spatial_set)
        } else {
            spatial_set
        };

        let baseline = self.clients[&client_id].baseline_for().cloned();
        let mut records: Vec<SnapshotRecord> = Vec::new();
        // Despawns: known to the client but gone or no longer relevant.
        let known: Vec<NetId> = self.clients[&client_id].known.iter().copied().collect();
        for id in known {
            let gone = !self.entities.contains_key(&id);
            let irrelevant = self.entities.get(&id).is_some_and(|state| {
                !self.entity_relevant(
                    &self.clients[&client_id].clone_view(),
                    id,
                    state,
                    &relevant_set,
                )
            });
            if gone || irrelevant {
                records.push(SnapshotRecord {
                    kind: SnapshotRecordKind::Despawn,
                    id,
                    quantized: QuantizedEntity::default(),
                    force_full: false,
                });
            }
        }
        // Priority inputs for ordering.
        let view_position = view.position;
        let mut inputs: Vec<PriorityInput> = Vec::new();
        for (id, state) in &self.entities {
            if !self.entity_relevant(
                &self.clients[&client_id].clone_view(),
                *id,
                state,
                &relevant_set,
            ) {
                continue;
            }
            let quantized = quantize_state(state);
            let client = &self.clients[&client_id];
            let force_full = self.dormancy.has_full_delta(client_id, *id);
            let kind = if !client.known.contains(id)
                || baseline.as_ref().is_none_or(|base| !base.contains_key(id))
            {
                SnapshotRecordKind::Spawn {
                    archetype: state.archetype,
                    owner: state.owner,
                }
            } else {
                let base = baseline.as_ref().unwrap().get(id).unwrap();
                let mask = if force_full {
                    kAllEntityDeltaFields
                } else {
                    diff_mask(&quantized, base)
                };
                if mask == 0 {
                    continue;
                }
                SnapshotRecordKind::Update { mask }
            };
            let distance = {
                let dx = state.position.x - view_position.x;
                let dz = state.position.z - view_position.z;
                (dx * dx + dz * dz).sqrt()
            };
            let age = tick.saturating_sub(client.last_sent_tick.get(id).copied().unwrap_or(tick));
            inputs.push(PriorityInput {
                id: *id,
                distance,
                age_ticks: age,
                gameplay: self.gameplay_priority.get(id).copied().unwrap_or(0),
                always_relevant: self.always_relevant.get(id).copied().unwrap_or(false),
                owned: client.player_id != 0 && state.owner == client.player_id,
            });
            records.push(SnapshotRecord {
                kind,
                id: *id,
                quantized,
                force_full,
            });
        }
        // Order records by priority (despawns first in packed order, they are tiny).
        let ordered = prioritize(&inputs, &PriorityWeights::default());
        let rank: HashMap<NetId, usize> = ordered
            .iter()
            .enumerate()
            .map(|(index, (id, _))| (*id, index))
            .collect();
        records.sort_by(|a, b| {
            let despawn_rank =
                |record: &SnapshotRecord| !matches!(record.kind, SnapshotRecordKind::Despawn);
            despawn_rank(a).cmp(&despawn_rank(b)).then_with(|| {
                match (rank.get(&a.id), rank.get(&b.id)) {
                    (Some(x), Some(y)) => x.cmp(y),
                    (Some(_), None) => std::cmp::Ordering::Less,
                    (None, Some(_)) => std::cmp::Ordering::Greater,
                    (None, None) => a.id.pack().cmp(&b.id.pack()),
                }
            })
        });

        // Group into chunks under payload + bandwidth budgets; never split a record.
        let unlimited = self.bandwidth.unlimited();
        self.bandwidth.begin_tick(client_id);
        let tick_budget = if unlimited {
            0
        } else {
            self.bandwidth.remaining(client_id)
        };
        let payload_cap = if unlimited {
            self.max_payload
        } else {
            self.max_payload.min(self.bandwidth.max_payload() as usize)
        };
        let record_budget = payload_cap.saturating_sub(SNAPSHOT_HEADER_BYTES);
        let mut groups: Vec<Vec<SnapshotRecord>> = Vec::new();
        let mut wire_used = 0usize;
        for record in records {
            let payload_bytes = match &record.kind {
                SnapshotRecordKind::Spawn { .. } => 4 + 4 + 53,
                SnapshotRecordKind::Update { mask } => update_payload_size(*mask),
                SnapshotRecordKind::Despawn => 0,
            };
            let record_bytes = 1 + 5 + payload_bytes;
            if groups.is_empty() {
                groups.push(Vec::new());
                wire_used = kPacketHeaderSize + SNAPSHOT_HEADER_BYTES;
            }
            let group_bytes: usize = SNAPSHOT_HEADER_BYTES
                + groups
                    .last()
                    .unwrap()
                    .iter()
                    .map(|r| {
                        let payload = match &r.kind {
                            SnapshotRecordKind::Spawn { .. } => 4 + 4 + 53,
                            SnapshotRecordKind::Update { mask } => update_payload_size(*mask),
                            SnapshotRecordKind::Despawn => 0,
                        };
                        1 + 5 + payload
                    })
                    .sum::<usize>();
            if !groups.last().unwrap().is_empty() && group_bytes + record_bytes > record_budget {
                groups.push(Vec::new());
                wire_used += kPacketHeaderSize + SNAPSHOT_HEADER_BYTES;
            }
            let group_now = SNAPSHOT_HEADER_BYTES
                + groups.last().unwrap().iter().map(|_| 0usize).sum::<usize>();
            let _ = group_now;
            let payload_overflow = if groups.last().unwrap().is_empty() {
                record_bytes > record_budget
            } else {
                group_bytes + record_bytes > record_budget
            };
            let wire_overflow = !unlimited && wire_used + record_bytes > tick_budget as usize;
            if payload_overflow || wire_overflow {
                if groups.last().unwrap().is_empty() {
                    groups.pop();
                }
                break;
            }
            groups.last_mut().unwrap().push(record);
            wire_used += record_bytes;
        }
        if groups.is_empty()
            && (unlimited || tick_budget as usize >= kPacketHeaderSize + SNAPSHOT_HEADER_BYTES)
        {
            groups.push(Vec::new());
        }
        for group in &mut groups {
            group.sort_by_key(|record| record.id.pack());
        }

        let baseline_tick = self.clients[&client_id].acked_tick;
        let mut chunks = Vec::with_capacity(groups.len());
        let mut sent: Vec<SnapshotRecord> = Vec::new();
        for (group_index, group) in groups.iter().enumerate() {
            let mut writer = BitWriter::new();
            writer.write_u8(crate::types::NetMessageType::Snapshot as u8);
            writer.write_u32(tick);
            writer.write_u32(baseline_tick);
            writer.write_u32(self.schema_hash);
            writer.write_u16(group_index as u16);
            writer.write_u16(groups.len() as u16);
            writer.write_u16(group.len() as u16);
            let mut previous = 0u32;
            for record in group {
                let packed = record.id.pack();
                writer.write_u8(match record.kind {
                    SnapshotRecordKind::Spawn { .. } => RECORD_SPAWN,
                    SnapshotRecordKind::Update { .. } => RECORD_UPDATE,
                    SnapshotRecordKind::Despawn => RECORD_DESPAWN,
                });
                writer.write_varint(packed.wrapping_sub(previous));
                match &record.kind {
                    SnapshotRecordKind::Spawn { archetype, owner } => {
                        writer.write_u32(*archetype);
                        writer.write_u32(*owner);
                        write_fields(&mut writer, &record.quantized, kAllEntityDeltaFields);
                    }
                    SnapshotRecordKind::Update { mask } => {
                        writer.write_u8(*mask);
                        write_fields(&mut writer, &record.quantized, *mask);
                    }
                    SnapshotRecordKind::Despawn => {}
                }
                previous = packed;
                sent.push(record.clone());
            }
            let chunk = writer.take();
            wire_used = chunk.len() + kPacketHeaderSize;
            let _ = wire_used;
            self.bandwidth
                .consume(client_id, (chunk.len() + kPacketHeaderSize) as u32);
            chunks.push(chunk);
        }

        // Advance the sent baseline from records actually written this build.
        let client = self.clients.get_mut(&client_id).expect("client exists");
        let slot = (tick as usize) % BASELINE_RING;
        let mut next = client.baseline_for().cloned().unwrap_or_default();
        for record in &sent {
            match record.kind {
                SnapshotRecordKind::Despawn => {
                    next.remove(&record.id);
                    client.known.remove(&record.id);
                    client.last_sent_tick.remove(&record.id);
                }
                _ => {
                    next.insert(record.id, record.quantized.clone());
                    client.known.insert(record.id);
                    client.last_sent_tick.insert(record.id, tick);
                    if record.force_full {
                        self.dormancy.take_full_delta(client_id, record.id);
                    }
                }
            }
        }
        client.ring[slot] = next;
        client.ring_tick[slot] = tick;
        chunks
    }
}

trait CloneView {
    fn clone_view(&self) -> ClientState;
}

impl CloneView for ClientState {
    fn clone_view(&self) -> ClientState {
        ClientState {
            acked_tick: self.acked_tick,
            ring: self.ring.clone(),
            ring_tick: self.ring_tick.clone(),
            known: self.known.clone(),
            last_sent_tick: self.last_sent_tick.clone(),
            view: self.view,
            player_id: self.player_id,
            team_id: self.team_id,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SnapshotRecordView {
    Spawn,
    Update,
    Despawn,
}

#[derive(Clone, Debug)]
pub struct DecodedRecord {
    pub id: NetId,
    pub kind: SnapshotRecordView,
    /// Full quantized state for Spawn; delta fields only (by `mask`) for Update.
    pub quantized: Option<QuantizedEntity>,
    pub mask: u8,
    /// Spawn archetype/owner (0 for updates/despawns).
    pub archetype: u32,
    pub owner: u32,
}

#[derive(Clone, Debug)]
pub struct DecodedSnapshot {
    pub tick: u32,
    pub baseline_tick: u32,
    pub schema_hash: u32,
    pub chunk_index: u16,
    pub chunk_count: u16,
    pub records: Vec<DecodedRecord>,
}

pub fn decode_snapshot(payload: &[u8]) -> Option<DecodedSnapshot> {
    let mut reader = BitReader::new(payload);
    if reader.read_u8()? != crate::types::NetMessageType::Snapshot as u8 {
        return None;
    }
    let tick = reader.read_u32()?;
    let baseline_tick = reader.read_u32()?;
    let schema_hash = reader.read_u32()?;
    let chunk_index = reader.read_u16()?;
    let chunk_count = reader.read_u16()?;
    let record_count = reader.read_u16()?;
    let mut records = Vec::new();
    let mut previous = 0u32;
    for _ in 0..record_count {
        let kind = reader.read_u8()?;
        let delta = reader.read_varint()?;
        let packed = previous.wrapping_add(delta);
        previous = packed;
        let id = NetId::unpack(packed);
        match kind {
            RECORD_SPAWN => {
                let archetype = reader.read_u32()?;
                let owner = reader.read_u32()?;
                let mut quantized = QuantizedEntity::default();
                if !read_fields(&mut reader, &mut quantized, kAllEntityDeltaFields) {
                    return None;
                }
                records.push(DecodedRecord {
                    id,
                    kind: SnapshotRecordView::Spawn,
                    quantized: Some(quantized),
                    mask: kAllEntityDeltaFields,
                    archetype,
                    owner,
                });
            }
            RECORD_UPDATE => {
                let mask = reader.read_u8()?;
                let mut quantized = QuantizedEntity::default();
                if !read_fields(&mut reader, &mut quantized, mask) {
                    return None;
                }
                records.push(DecodedRecord {
                    id,
                    kind: SnapshotRecordView::Update,
                    quantized: Some(quantized),
                    mask,
                    archetype: 0,
                    owner: 0,
                });
            }
            RECORD_DESPAWN => {
                records.push(DecodedRecord {
                    id,
                    kind: SnapshotRecordView::Despawn,
                    quantized: None,
                    mask: 0,
                    archetype: 0,
                    owner: 0,
                });
            }
            _ => return None,
        }
    }
    if !reader.at_end() {
        return None;
    }
    Some(DecodedSnapshot {
        tick,
        baseline_tick,
        schema_hash,
        chunk_index,
        chunk_count,
        records,
    })
}

#[derive(Default)]
pub struct ReplicationClient {
    pub entities: HashMap<NetId, NetEntityState>,
    quantized: HashMap<NetId, QuantizedEntity>,
    acked_tick: u32,
    schema_hash: u32,
}

impl ReplicationClient {
    #[must_use]
    pub fn new(schema_hash: u32) -> Self {
        Self {
            entities: HashMap::new(),
            quantized: HashMap::new(),
            acked_tick: u32::MAX,
            schema_hash,
        }
    }

    pub fn apply_snapshot(&mut self, payload: &[u8]) -> Option<u32> {
        let decoded = decode_snapshot(payload)?;
        if decoded.schema_hash != self.schema_hash && self.schema_hash != 0 {
            return None;
        }
        if decoded.baseline_tick != u32::MAX
            && decoded.baseline_tick != self.acked_tick
            && !self.entities.is_empty()
        {
            return None; // stale baseline: reject, caller resyncs
        }
        for record in decoded.records {
            let id = record.id;
            match record.kind {
                SnapshotRecordView::Spawn => {
                    let quantized = record.quantized.expect("spawn carries quantized state");
                    let mut state = state_from_quantized(&quantized);
                    state.archetype = record.archetype;
                    state.owner = record.owner;
                    self.quantized.insert(id, quantized);
                    self.entities.insert(id, state);
                }
                SnapshotRecordView::Update => {
                    let delta = record.quantized.expect("update carries delta fields");
                    let mut merged = self.quantized.get(&id).cloned().unwrap_or_default();
                    if record.mask & DELTA_POSITION != 0 {
                        merged.position = delta.position;
                    }
                    if record.mask & DELTA_ROTATION != 0 {
                        merged.rotation = delta.rotation;
                    }
                    if record.mask & DELTA_SCALE != 0 {
                        merged.scale = delta.scale;
                    }
                    if record.mask & DELTA_USER_STATE != 0 {
                        merged.user_state = delta.user_state;
                    }
                    if record.mask & DELTA_VELOCITY != 0 {
                        merged.velocity = delta.velocity;
                    }
                    if record.mask & DELTA_HEALTH != 0 {
                        merged.health = delta.health;
                    }
                    if record.mask & DELTA_STATE != 0 {
                        merged.state = delta.state;
                    }
                    let mut full = state_from_quantized(&merged);
                    if let Some(existing) = self.entities.get(&id) {
                        full.archetype = existing.archetype;
                        full.owner = existing.owner;
                    }
                    self.quantized.insert(id, merged);
                    self.entities.insert(id, full);
                }
                SnapshotRecordView::Despawn => {
                    self.entities.remove(&id);
                    self.quantized.remove(&id);
                }
            }
        }
        self.acked_tick = decoded.tick;
        Some(decoded.tick)
    }

    #[must_use]
    pub fn acked_tick(&self) -> u32 {
        self.acked_tick
    }

    #[must_use]
    pub fn entity_count(&self) -> usize {
        self.entities.len()
    }
}

#[must_use]
pub fn encode_snapshot_ack(tick: u32) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u8(crate::types::NetMessageType::SnapshotAck as u8);
    writer.write_u32(tick);
    writer.take()
}

pub fn decode_snapshot_ack(payload: &[u8]) -> Option<u32> {
    let mut reader = BitReader::new(payload);
    if reader.read_u8()? != crate::types::NetMessageType::SnapshotAck as u8 {
        return None;
    }
    let tick = reader.read_u32()?;
    reader.at_end().then_some(tick)
}

pub fn encode_wake(id: NetId) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u8(crate::types::NetMessageType::Wake as u8);
    writer.write_u32(id.pack());
    writer.take()
}

pub fn decode_wake(payload: &[u8]) -> Option<NetId> {
    let mut reader = BitReader::new(payload);
    if reader.read_u8()? != crate::types::NetMessageType::Wake as u8 {
        return None;
    }
    let packed = reader.read_u32()?;
    reader.at_end().then_some(NetId::unpack(packed))
}
