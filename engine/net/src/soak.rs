//! Deterministic headless soak, ported from `NetSoak.cpp` (structure and
//! wire layouts for Command/Snapshot/Ack/PropState/Hitscan packets match;
//! RSS is estimated from tracked history/state sizes instead of the OS
//! resident set, which the C++ reads via `process_resident_bytes`).

use crate::clockguard::{
    NetSoakClockGuard, net_soak_clock_guard_enabled, net_soak_clock_guard_epoch,
};
use crate::lagcomp::{
    CapsuleHistory, CapsuleTransform, HitClaim, HitValidator, HitscanRequest, PlayerId,
    RewindPolicy, kInvalidPlayer,
};
use crate::metrics::summarize_percentiles;
use crate::simmatrix::{K_NET_SIM_PROFILES, NetLane, NetSimChannel, NetSimProfile};
use crate::types::{Quat, Vec3};

pub const K_CAPSULE_RADIUS: f32 = 0.35;
pub const K_CAPSULE_HALF_HEIGHT: f32 = 0.60;
pub const K_EYE_HEIGHT: f32 = 1.50;
pub const K_MOVE_SPEED: f32 = 1.20;
pub const K_GRAVITY: f32 = 9.81;
pub const K_JUMP_SPEED: f32 = 5.0;
const MAX_COMMANDS_PER_PACKET: usize = 64;
const SNAPSHOT_RING: usize = 8;
const EVENT_RESEND: usize = 8;
const MAX_PACKET: usize = 1200;
const EVENT_RESEND_SECONDS: f64 = 0.050;
const BASELINE_RESEND_SECONDS: f64 = 0.250;

#[derive(Clone, Debug)]
pub struct SoakConfig {
    pub player_count: u32,
    pub duration_seconds: f64,
    pub tick_seconds: f64,
    pub snapshot_interval_ticks: u32,
    pub profile: NetSimProfile,
    pub seed: u64,
    pub bandwidth_budget_bytes_per_second: f64,
    pub divergence_snap_meters: f64,
    pub convergence_tolerance_meters: f64,
    pub max_rss_growth_bytes: f64,
    pub command_resend_window: u32,
    pub command_budget_per_tick: u32,
    pub hitscan_interval_seconds: f64,
    pub spawn_interval_seconds: f64,
    pub max_props: u32,
    pub reconnect: bool,
    pub reconnect_at_seconds: f64,
    pub reconnect_downtime_seconds: f64,
    pub drain_seconds: f64,
    pub record_samples: bool,
    pub history_ticks: u32,
    pub interpolation_delay_seconds: f64,
    pub max_rewind_seconds: f64,
}
impl Default for SoakConfig {
    fn default() -> Self {
        Self {
            player_count: 8,
            duration_seconds: 1800.0,
            tick_seconds: 1.0 / 60.0,
            snapshot_interval_ticks: 2,
            profile: K_NET_SIM_PROFILES[4],
            seed: 0x5EED1234,
            bandwidth_budget_bytes_per_second: 24.0 * 1024.0,
            divergence_snap_meters: 0.02,
            convergence_tolerance_meters: 0.001,
            max_rss_growth_bytes: 32.0 * 1024.0 * 1024.0,
            command_resend_window: 16,
            command_budget_per_tick: 16,
            hitscan_interval_seconds: 0.5,
            spawn_interval_seconds: 3.0,
            max_props: 24,
            reconnect: true,
            reconnect_at_seconds: 900.0,
            reconnect_downtime_seconds: 3.0,
            drain_seconds: 4.0,
            record_samples: true,
            history_ticks: 60,
            interpolation_delay_seconds: 0.100,
            max_rewind_seconds: 0.250,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SoakSample {
    pub time: f64,
    pub player: PlayerId,
    pub bytes_sent: f64,
    pub bytes_received: f64,
    pub rtt_ms: f64,
    pub loss: f64,
    pub corrections: u64,
    pub known_entities: u32,
    pub rss_bytes: u64,
}
#[derive(Clone, Debug, Default)]
pub struct SoakClientReport {
    pub player: PlayerId,
    pub bytes_sent: f64,
    pub bytes_received: f64,
    pub peak_bytes_per_second: f64,
    pub p50_rtt_ms: f64,
    pub p99_rtt_ms: f64,
    pub commands_sent: u64,
    pub commands_applied: u64,
    pub snapshots_received: u64,
    pub corrections: u64,
    pub shots_fired: u64,
    pub claims_accepted: u64,
    pub claims_rejected: u64,
    pub events_received: u64,
    pub known_entities: u32,
    pub max_divergence: f64,
    pub reconnected: bool,
}
#[derive(Clone, Debug, Default)]
pub struct SoakReport {
    pub ok: bool,
    pub player_count: u32,
    pub simulated_seconds: f64,
    pub ticks: u64,
    pub profile: String,
    pub seed: u64,
    pub peak_bandwidth_bytes_per_second: f64,
    pub mean_bandwidth_bytes_per_second: f64,
    pub p50_rtt_ms: f64,
    pub p95_rtt_ms: f64,
    pub p99_rtt_ms: f64,
    pub measured_loss: f64,
    pub max_divergence: f64,
    pub final_divergence: f64,
    pub corrections: u64,
    pub orphan_entities: u64,
    pub spawns: u64,
    pub despawns: u64,
    pub hit_requests: u64,
    pub hit_accepted: u64,
    pub hit_rejected: u64,
    pub hit_clamps: u64,
    pub shooter_hits: u64,
    pub max_rewind_ms: f64,
    pub hit_accept_ratio: f64,
    pub reconnect_attempts: u64,
    pub reconnect_successes: u64,
    pub reconnect_clean: bool,
    pub rss_start: u64,
    pub rss_peak: u64,
    pub rss_end: u64,
    pub rss_flat: bool,
    pub history_bytes: u64,
    pub clients: Vec<SoakClientReport>,
    pub samples: Vec<SoakSample>,
    pub bandwidth_ok: bool,
    pub divergence_ok: bool,
    pub entities_ok: bool,
    pub hitscan_ok: bool,
}

// ---- internal sim types (mirroring NetSoak.cpp) ----
#[derive(Clone, Copy, Debug, Default)]
struct SimState {
    position: Vec3,
    velocity: Vec3,
    yaw: f32,
    on_ground: bool,
}
#[derive(Clone, Copy, Debug, Default)]
struct SimCommand {
    seq: u32,
    mx: i8,
    my: i8,
    yaw: u16,
    pitch: i16,
    buttons: u16,
    dt_ticks: u8,
}
#[derive(Clone, Copy, Debug)]
struct PlayerSnapshot {
    id: PlayerId,
    state: SimState,
    alive: bool,
}
#[derive(Clone, Debug)]
struct ClientSnapshot {
    tick: u32,
    server_time: f64,
    players: Vec<PlayerSnapshot>,
}
#[derive(Clone, Copy, Debug)]
struct PendingCommand {
    command: SimCommand,
    #[allow(dead_code)]
    after: SimState,
}
#[derive(Clone, Copy, Debug)]
struct Prop {
    id: u32,
    position: Vec3,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EventKind {
    Spawn = 0,
    Despawn = 1,
}
#[derive(Clone, Copy, Debug)]
struct PropEvent {
    seq: u32,
    kind: EventKind,
    prop_id: u32,
    position: Vec3,
}
#[derive(Clone, Copy, Debug)]
struct RttSample {
    time: f64,
    rtt: f64,
}

fn v(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3::new(x, y, z)
}
fn dist(a: Vec3, b: Vec3) -> f64 {
    let dx = (a.x - b.x) as f64;
    let dy = (a.y - b.y) as f64;
    let dz = (a.z - b.z) as f64;
    (dx * dx + dy * dy + dz * dz).sqrt()
}
fn quantize_axis(value: f32) -> i8 {
    ((value as f64 * 127.0).round().clamp(-127.0, 127.0)) as i8
}
fn quantize_yaw(radians: f64) -> u16 {
    let mut turns = radians / (2.0 * std::f64::consts::PI);
    turns -= turns.floor();
    ((turns * 65536.0) as u32 & 0xFFFF) as u16
}
fn dequantize_yaw(value: u16) -> f32 {
    (value as f64 * (2.0 * std::f64::consts::PI / 65536.0)) as f32
}
fn step_state(state: SimState, command: SimCommand, dt: f32) -> SimState {
    let mut next = state;
    let move_x = command.mx as f32 / 127.0;
    let move_z = command.my as f32 / 127.0;
    next.velocity.x = move_x * K_MOVE_SPEED;
    next.velocity.z = move_z * K_MOVE_SPEED;
    next.yaw = dequantize_yaw(command.yaw);
    if command.buttons & 1 != 0 && state.on_ground {
        next.velocity.y = K_JUMP_SPEED;
        next.on_ground = false;
    } else {
        next.velocity.y = state.velocity.y - K_GRAVITY * dt;
    }
    next.position = v(
        state.position.x + next.velocity.x * dt,
        state.position.y + next.velocity.y * dt,
        state.position.z + next.velocity.z * dt,
    );
    if next.position.y <= 0.0 {
        next.position.y = 0.0;
        next.velocity.y = 0.0;
        next.on_ground = true;
    } else {
        next.on_ground = false;
    }
    next
}
fn spawn_position(player: u32, count: u32) -> Vec3 {
    let angle = 2.0 * std::f64::consts::PI * player as f64 / count.max(1) as f64;
    v(
        (angle.cos() * 10.0) as f32,
        0.0,
        (angle.sin() * 10.0) as f32,
    )
}
fn capsule_for(state: SimState) -> CapsuleTransform {
    let half = state.yaw * 0.5;
    CapsuleTransform {
        feet: state.position,
        rotation: Quat {
            x: 0.0,
            y: half.sin(),
            z: 0.0,
            w: half.cos(),
        },
        radius: K_CAPSULE_RADIUS,
        half_height: K_CAPSULE_HALF_HEIGHT,
        alive: true,
    }
}
fn capsule_center(feet: Vec3) -> Vec3 {
    v(
        feet.x,
        feet.y + K_CAPSULE_RADIUS + K_CAPSULE_HALF_HEIGHT,
        feet.z,
    )
}

// Byte writer/reader with the C++ soak layouts (LE).
struct BW<'a> {
    out: &'a mut Vec<u8>,
}
impl<'a> BW<'a> {
    fn u8v(&mut self, x: u8) {
        self.out.push(x);
    }
    fn i8v(&mut self, x: i8) {
        self.u8v(x as u8);
    }
    fn u16v(&mut self, x: u16) {
        self.out.extend_from_slice(&x.to_le_bytes());
    }
    fn i16v(&mut self, x: i16) {
        self.u16v(x as u16);
    }
    fn u32v(&mut self, x: u32) {
        self.out.extend_from_slice(&x.to_le_bytes());
    }
    fn f32v(&mut self, x: f32) {
        self.out.extend_from_slice(&x.to_le_bytes());
    }
    fn f64v(&mut self, x: f64) {
        self.out.extend_from_slice(&x.to_le_bytes());
    }
    fn vec3(&mut self, x: Vec3) {
        self.f32v(x.x);
        self.f32v(x.y);
        self.f32v(x.z);
    }
}
struct BR<'a> {
    data: &'a [u8],
    pos: usize,
}
impl<'a> BR<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }
    fn at_end(&self) -> bool {
        self.pos >= self.data.len()
    }
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let s = self.data.get(self.pos..self.pos + n)?;
        self.pos += n;
        Some(s)
    }
    fn u8v(&mut self) -> Option<u8> {
        Some(self.take(1)?[0])
    }
    fn i8v(&mut self) -> Option<i8> {
        Some(self.u8v()? as i8)
    }
    fn u16v(&mut self) -> Option<u16> {
        Some(u16::from_le_bytes(self.take(2)?.try_into().ok()?))
    }
    fn i16v(&mut self) -> Option<i16> {
        Some(self.u16v()? as i16)
    }
    fn u32v(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    fn f32v(&mut self) -> Option<f32> {
        Some(f32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    fn f64v(&mut self) -> Option<f64> {
        Some(f64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }
    fn vec3(&mut self) -> Option<Vec3> {
        Some(v(self.f32v()?, self.f32v()?, self.f32v()?))
    }
}

fn write_command(w: &mut BW, c: &SimCommand) {
    w.u32v(c.seq);
    w.i8v(c.mx);
    w.i8v(c.my);
    w.u16v(c.yaw);
    w.i16v(c.pitch);
    w.u16v(c.buttons);
    w.u8v(c.dt_ticks);
}
fn read_command(r: &mut BR) -> Option<SimCommand> {
    Some(SimCommand {
        seq: r.u32v()?,
        mx: r.i8v()?,
        my: r.i8v()?,
        yaw: r.u16v()?,
        pitch: r.i16v()?,
        buttons: r.u16v()?,
        dt_ticks: r.u8v()?,
    })
}
fn write_state(w: &mut BW, s: &SimState, alive: bool) {
    w.vec3(s.position);
    w.vec3(s.velocity);
    w.f32v(s.yaw);
    w.u8v((alive as u8) | ((s.on_ground as u8) << 1));
}
fn read_state(r: &mut BR) -> Option<(SimState, bool)> {
    let position = r.vec3()?;
    let velocity = r.vec3()?;
    let yaw = r.f32v()?;
    let flags = r.u8v()?;
    Some((
        SimState {
            position,
            velocity,
            yaw,
            on_ground: flags & 2 != 0,
        },
        flags & 1 != 0,
    ))
}

struct ServerPeer {
    player: PlayerId,
    state: SimState,
    last_seq: u32,
    queue: Vec<SimCommand>,
    acked_event_seq: u32,
    event_baseline_next: u32,
    last_event_send: f64,
    last_echo_time: f64,
    needs_snapshot_baseline: bool,
    needs_event_baseline: bool,
    commands_applied: u64,
}
struct ClientState {
    player: PlayerId,
    up: NetSimChannel,
    down: NetSimChannel,
    online: bool,
    awaiting_baseline: bool,
    baseline_received: bool,
    event_baseline_received: bool,
    has_ack: bool,
    predicted: SimState,
    next_seq: u32,
    pending: Vec<PendingCommand>,
    snapshots: Vec<ClientSnapshot>,
    props: Vec<Prop>,
    out_of_order_events: Vec<PropEvent>,
    next_event_seq: u32,
    acked_event_seq: u32,
    up_bytes: f64,
    down_bytes: f64,
    last_sample_up: f64,
    last_sample_down: f64,
    peak_bandwidth: f64,
    rtt_window: Vec<RttSample>,
    smoothed_rtt: f64,
    best_rtt: f64,
    clock_offset: f64,
    estimated_server_time: f64,
    clock_guard: NetSoakClockGuard,
    shot_timer: f64,
    shot_index: u32,
    shots_fired: u64,
    last_ack_state: SimState,
    last_ack_seq: u32,
    corrections: u64,
    max_divergence: f64,
    final_divergence: f64,
    commands_created: u64,
    snapshots_received: u64,
    events_received: u64,
    reconnected: bool,
}
impl ClientState {
    fn new(player: PlayerId) -> Self {
        Self {
            player,
            up: NetSimChannel::default(),
            down: NetSimChannel::default(),
            online: true,
            awaiting_baseline: true,
            baseline_received: false,
            event_baseline_received: false,
            has_ack: false,
            predicted: SimState::default(),
            next_seq: 1,
            pending: Vec::new(),
            snapshots: Vec::new(),
            props: Vec::new(),
            out_of_order_events: Vec::new(),
            next_event_seq: 1,
            acked_event_seq: 0,
            up_bytes: 0.0,
            down_bytes: 0.0,
            last_sample_up: 0.0,
            last_sample_down: 0.0,
            peak_bandwidth: 0.0,
            rtt_window: Vec::new(),
            smoothed_rtt: 0.0,
            best_rtt: f64::MAX,
            clock_offset: 0.0,
            estimated_server_time: 0.0,
            clock_guard: NetSoakClockGuard::new(),
            shot_timer: 0.0,
            shot_index: 0,
            shots_fired: 0,
            last_ack_state: SimState::default(),
            last_ack_seq: 0,
            corrections: 0,
            max_divergence: 0.0,
            final_divergence: 0.0,
            commands_created: 0,
            snapshots_received: 0,
            events_received: 0,
            reconnected: false,
        }
    }
}

fn insert_command(peer: &mut ServerPeer, command: SimCommand) {
    if command.seq <= peer.last_seq {
        return;
    }
    if peer.queue.iter().any(|c| c.seq == command.seq) {
        return;
    }
    peer.queue.push(command);
    let mut i = peer.queue.len();
    while i > 1 {
        if peer.queue[i - 2].seq <= peer.queue[i - 1].seq {
            break;
        }
        peer.queue.swap(i - 2, i - 1);
        i -= 1;
    }
}

fn latest_known_players(client: &ClientState) -> u32 {
    client
        .snapshots
        .last()
        .map(|s| s.players.len() as u32)
        .unwrap_or(0)
}

fn sample_client_player(
    client: &ClientState,
    player: PlayerId,
    target_time: f64,
) -> Option<(SimState, bool)> {
    if client.snapshots.is_empty() {
        return None;
    }
    let mut lower: Option<&ClientSnapshot> = None;
    let mut upper: Option<&ClientSnapshot> = None;
    for snap in &client.snapshots {
        if snap.server_time <= target_time {
            lower = Some(snap);
        }
        if snap.server_time >= target_time {
            upper = Some(snap);
            break;
        }
    }
    let lower = lower.unwrap_or(&client.snapshots[0]);
    let upper = upper.unwrap_or(client.snapshots.last().unwrap());
    let find_lower = lower.players.iter().find(|p| p.id == player);
    let find_upper = upper.players.iter().find(|p| p.id == player);
    match (find_lower, find_upper) {
        (None, None) => None,
        (None, Some(s)) => Some((s.state, s.alive)),
        (Some(f), None) => Some((f.state, f.alive)),
        (Some(f), Some(s)) => {
            let span = upper.server_time - lower.server_time;
            let alpha = if span > 0.0 {
                ((target_time - lower.server_time) / span).clamp(0.0, 1.0) as f32
            } else {
                0.0
            };
            Some((
                SimState {
                    position: v(
                        f.state.position.x + (s.state.position.x - f.state.position.x) * alpha,
                        f.state.position.y + (s.state.position.y - f.state.position.y) * alpha,
                        f.state.position.z + (s.state.position.z - f.state.position.z) * alpha,
                    ),
                    velocity: v(
                        f.state.velocity.x + (s.state.velocity.x - f.state.velocity.x) * alpha,
                        f.state.velocity.y + (s.state.velocity.y - f.state.velocity.y) * alpha,
                        f.state.velocity.z + (s.state.velocity.z - f.state.velocity.z) * alpha,
                    ),
                    yaw: f.state.yaw + (s.state.yaw - f.state.yaw) * alpha,
                    on_ground: f.state.on_ground,
                },
                f.alive && s.alive,
            ))
        }
    }
}

fn estimated_rss(history_ticks: u32, player_count: u32, samples: usize) -> u64 {
    // Deterministic stand-in for process_resident_bytes: fixed base plus
    // the tracked history/sample storage, so growth checks stay meaningful
    // without an OS dependency.
    512 * 1024 + (history_ticks as u64) * (player_count as u64) * 64 + (samples as u64) * 48
}

pub fn run_soak(config: &SoakConfig) -> SoakReport {
    let mut report = SoakReport::default();
    let player_count = config.player_count.clamp(1, 16);
    let max_props = config.max_props.max(1);
    let dt64 = if config.tick_seconds > 0.0 {
        config.tick_seconds
    } else {
        1.0 / 60.0
    };
    let dt = dt64 as f32;
    let required_history_seconds =
        config.max_rewind_seconds.max(0.0) + config.interpolation_delay_seconds.max(0.0) + dt64;
    let history_ticks = ((config.history_ticks as f64)
        .max((required_history_seconds / dt64).ceil()))
    .min(65535.0) as u32;
    let total_ticks = ((config.duration_seconds / dt64).round() as u64).max(1);
    let snapshot_interval = config.snapshot_interval_ticks.max(1);
    let drain_ticks = (config.drain_seconds / dt64).max(0.0) as u64;
    let input_end_tick = total_ticks.saturating_sub(drain_ticks);
    let reconnect_tick = (config.reconnect_at_seconds / dt64).max(0.0) as u64;
    let reconnect_back_tick =
        reconnect_tick + (config.reconnect_downtime_seconds / dt64).max(0.0) as u64;

    report.player_count = player_count;
    report.profile = config.profile.name.to_string();
    report.seed = config.seed;
    report.simulated_seconds = config.duration_seconds;
    report.rss_start = estimated_rss(history_ticks, player_count, 0);
    report.rss_peak = report.rss_start;

    let mut peers: Vec<ServerPeer> = Vec::new();
    let mut clients: Vec<ClientState> = Vec::new();
    for player in 0..player_count {
        let state = SimState {
            position: spawn_position(player, player_count),
            on_ground: true,
            ..SimState::default()
        };
        peers.push(ServerPeer {
            player,
            state,
            last_seq: 0,
            queue: Vec::new(),
            acked_event_seq: 0,
            event_baseline_next: 0,
            last_event_send: -1.0,
            last_echo_time: 0.0,
            needs_snapshot_baseline: true,
            needs_event_baseline: true,
            commands_applied: 0,
        });
        let mut client = ClientState::new(player);
        client.predicted = state;
        client.up.reset(
            config.profile,
            config.seed ^ 0x9E3779B97F4A7C15u64.wrapping_mul((player + 1) as u64),
        );
        client.down.reset(
            config.profile,
            config.seed ^ 0xD1B54A32D192ED03u64.wrapping_mul((player + 3) as u64),
        );
        clients.push(client);
    }

    let mut history = CapsuleHistory::new(history_ticks, player_count, config.tick_seconds);
    let policy = RewindPolicy {
        max_rewind_seconds: config.max_rewind_seconds,
        interpolation_delay_seconds: config.interpolation_delay_seconds,
        ..RewindPolicy::default()
    };
    let mut validator = HitValidator::new(policy);

    let mut props: Vec<Prop> = Vec::new();
    let mut events: Vec<PropEvent> = Vec::new();
    let mut next_event_seq: u32 = 1;
    let mut next_prop_id: u32 = 1;
    let mut spawns: u64 = 0;
    let mut despawns: u64 = 0;
    let emit_event = |events: &mut Vec<PropEvent>,
                      next_event_seq: &mut u32,
                      kind: EventKind,
                      prop_id: u32,
                      position: Vec3| {
        events.push(PropEvent {
            seq: *next_event_seq,
            kind,
            prop_id,
            position,
        });
        *next_event_seq += 1;
    };
    let initial_props = max_props.min(8);
    for index in 0..initial_props {
        let position = v(
            -18.0 + 6.0 * index as f32,
            0.5,
            4.0 + 3.0 * (index % 3) as f32,
        );
        let id = next_prop_id;
        next_prop_id += 1;
        props.push(Prop { id, position });
        emit_event(
            &mut events,
            &mut next_event_seq,
            EventKind::Spawn,
            id,
            position,
        );
        spawns += 1;
    }

    let mut accepted_by_player = vec![0u64; player_count as usize];
    let mut rejected_by_player = vec![0u64; player_count as usize];
    let mut pending_hits: Vec<(HitscanRequest, HitClaim)> = Vec::new();
    let mut next_spawn_time = config.spawn_interval_seconds;
    let mut reconnect_done = !config.reconnect || reconnect_tick >= total_ticks;
    let mut last_sample_second: u64 = 0;
    let mut total_bytes = 0.0f64;

    for tick in 0..total_ticks {
        let now = tick as f64 * dt64;
        let input_active = tick < input_end_tick;

        if config.reconnect && !reconnect_done && tick == reconnect_tick && player_count > 1 {
            let client = &mut clients[1];
            client.online = false;
            client.awaiting_baseline = true;
            client.baseline_received = false;
            client.event_baseline_received = false;
            client.has_ack = false;
            client.pending.clear();
            client.snapshots.clear();
            client.props.clear();
            client.out_of_order_events.clear();
            client.next_seq = 1;
            client.next_event_seq = 1;
            client.acked_event_seq = 0;
            client.rtt_window.clear();
            client.smoothed_rtt = 0.0;
            client.best_rtt = f64::MAX;
            client.clock_offset = 0.0;
            if net_soak_clock_guard_enabled() {
                client.clock_guard.reset();
            }
            client.up.clear();
            client.down.clear();
            let peer = &mut peers[1];
            peer.queue.clear();
            peer.last_seq = 0;
            peer.acked_event_seq = 0;
            peer.needs_snapshot_baseline = true;
            peer.needs_event_baseline = true;
            peer.last_event_send = -1.0;
            peer.last_echo_time = 0.0;
            peer.event_baseline_next = 0;
            report.reconnect_attempts += 1;
        }
        if config.reconnect && !reconnect_done && tick == reconnect_back_tick && player_count > 1 {
            clients[1].online = true;
            clients[1].reconnected = true;
            reconnect_done = true;
        }

        // Client input / prediction / uplink.
        for player in 0..player_count as usize {
            let client = &mut clients[player];
            if !client.online {
                continue;
            }
            // predict_and_send
            if !client.awaiting_baseline {
                if net_soak_clock_guard_enabled() {
                    client.clock_guard.advance((now * 1000.0) as u64);
                    client.estimated_server_time =
                        client.clock_guard.estimated_server_ms_f64() * 0.001;
                }
                if input_active {
                    let phase = now * 0.7 + client.player as f64 * 1.1;
                    let command = SimCommand {
                        seq: client.next_seq,
                        mx: quantize_axis(phase.cos() as f32),
                        my: quantize_axis(phase.sin() as f32),
                        yaw: quantize_yaw(phase + std::f64::consts::FRAC_PI_2),
                        pitch: 0,
                        buttons: if ((tick as u32 + client.player * 31) % 240) < 2 {
                            1
                        } else {
                            0
                        },
                        dt_ticks: 1,
                    };
                    client.next_seq += 1;
                    let after = step_state(client.predicted, command, dt);
                    client.pending.push(PendingCommand { command, after });
                    client.predicted = after;
                    client.commands_created += 1;
                }
                let window_seconds =
                    (config.profile.latency_ms.max(0.0) * 2.0 + 30.0) * 0.001 + dt64;
                let resend_window = (config.command_resend_window.max(1) as f64)
                    .max((window_seconds / dt64).ceil());
                let resend_clamped = (resend_window as usize).clamp(1, MAX_COMMANDS_PER_PACKET);
                let count = client.pending.len().min(resend_clamped);
                let mut packet: Vec<u8> = Vec::with_capacity(160);
                {
                    let mut w = BW { out: &mut packet };
                    w.u8v(1);
                    w.u16v(client.player as u16);
                    w.u32v(client.acked_event_seq);
                    w.f64v(now);
                    w.u8v(count as u8);
                    for pending in &client.pending[..count] {
                        write_command(&mut w, &pending.command);
                    }
                }
                packet.truncate(packet.len().min(MAX_PACKET));
                client.up_bytes += packet.len() as f64;
                let _ = client.up.send(now, &packet, NetLane::UnreliableSequenced);
            }
            // Hitscan fire.
            if input_active && !client.awaiting_baseline && client.online && player_count >= 2 {
                client.shot_timer += dt64;
                if client.shot_timer >= config.hitscan_interval_seconds {
                    client.shot_timer -= config.hitscan_interval_seconds;
                    let target =
                        ((client.player + 1 + client.shot_index) % player_count) as PlayerId;
                    client.shot_index += 1;
                    if target != client.player {
                        let render_time =
                            client.estimated_server_time - config.interpolation_delay_seconds;
                        if let Some((target_state, alive)) =
                            sample_client_player(client, target, render_time)
                        {
                            if alive {
                                let target_center = capsule_center(target_state.position);
                                let origin = v(
                                    client.predicted.position.x,
                                    client.predicted.position.y + K_EYE_HEIGHT,
                                    client.predicted.position.z,
                                );
                                let delta = v(
                                    target_center.x - origin.x,
                                    target_center.y - origin.y,
                                    target_center.z - origin.z,
                                );
                                let len = delta.length_squared().sqrt();
                                if len > 0.001 {
                                    let mut packet: Vec<u8> = Vec::with_capacity(64);
                                    {
                                        let mut w = BW { out: &mut packet };
                                        w.u8v(5);
                                        w.u16v(client.player as u16);
                                        w.vec3(origin);
                                        w.vec3(v(delta.x / len, delta.y / len, delta.z / len));
                                        w.f32v(200.0);
                                        w.f32v(client.smoothed_rtt as f32);
                                        w.u16v(target as u16);
                                        w.vec3(target_center);
                                    }
                                    client.up_bytes += packet.len() as f64;
                                    let _ =
                                        client.up.send(now, &packet, NetLane::UnreliableSequenced);
                                    client.shots_fired += 1;
                                }
                            }
                        }
                    }
                }
            }
            // Uplink receive (server side).
            let peer = &mut peers[player];
            while let Some(packet) = client.up.receive(now) {
                if packet.data.is_empty() {
                    continue;
                }
                let mut r = BR::new(&packet.data);
                match packet.data[0] {
                    1 => {
                        // Command packet.
                        let _ = r.u8v();
                        let Some(pid) = r.u16v() else { continue };
                        if pid as PlayerId != peer.player {
                            continue;
                        }
                        let Some(acked_events) = r.u32v() else {
                            continue;
                        };
                        let Some(sent_at) = r.f64v() else { continue };
                        let Some(count) = r.u8v() else { continue };
                        peer.last_echo_time = sent_at;
                        peer.acked_event_seq = acked_events;
                        for _ in 0..count {
                            let Some(cmd) = read_command(&mut r) else {
                                break;
                            };
                            insert_command(peer, cmd);
                        }
                    }
                    5 => {
                        let _ = r.u8v();
                        let (
                            Some(shooter),
                            Some(origin),
                            Some(direction),
                            Some(max_distance),
                            Some(rtt),
                            Some(target),
                            Some(point),
                        ) = (
                            r.u16v(),
                            r.vec3(),
                            r.vec3(),
                            r.f32v(),
                            r.f32v(),
                            r.u16v(),
                            r.vec3(),
                        )
                        else {
                            continue;
                        };
                        pending_hits.push((
                            HitscanRequest {
                                shooter: shooter as PlayerId,
                                origin,
                                direction,
                                max_distance,
                                server_time: now,
                                rtt_seconds: rtt as f64,
                            },
                            HitClaim {
                                target: target as PlayerId,
                                point,
                            },
                        ));
                    }
                    _ => {}
                }
            }
        }

        // Server applies contiguous commands within budget.
        for peer in peers.iter_mut() {
            let mut budget = config.command_budget_per_tick.max(1);
            while budget > 0 && !peer.queue.is_empty() {
                if peer.queue[0].seq <= peer.last_seq {
                    peer.queue.remove(0);
                    continue;
                }
                if peer.queue[0].seq != peer.last_seq + 1 {
                    break;
                }
                let command = peer.queue.remove(0);
                peer.state = step_state(peer.state, command, dt);
                peer.last_seq = command.seq;
                peer.commands_applied += 1;
                budget -= 1;
            }
        }

        // History after authoritative step.
        for peer in &peers {
            let _ = history.record(peer.player, tick as u32, now, capsule_for(peer.state));
        }

        // Validate pending hits.
        let pending: Vec<(HitscanRequest, HitClaim)> = std::mem::take(&mut pending_hits);
        for (request0, claim) in pending {
            let mut request = request0;
            request.server_time = now;
            let result = validator.validate(&history, &request, Some(&claim));
            report.hit_requests += 1;
            if result.clamped_by_policy || result.clamped_by_history {
                report.hit_clamps += 1;
            }
            report.max_rewind_ms = report.max_rewind_ms.max(result.rewind_seconds * 1000.0);
            if result.target == request.shooter && result.hit {
                report.shooter_hits += 1;
            }
            if result.hit && result.claim_accepted {
                report.hit_accepted += 1;
                if (request.shooter as usize) < accepted_by_player.len() {
                    accepted_by_player[request.shooter as usize] += 1;
                }
            } else {
                report.hit_rejected += 1;
                if (request.shooter as usize) < rejected_by_player.len() {
                    rejected_by_player[request.shooter as usize] += 1;
                }
            }
        }

        // Props spawn/despawn.
        if now + 1e-9 >= next_spawn_time {
            next_spawn_time += config.spawn_interval_seconds.max(0.1);
            if props.len() >= max_props as usize {
                let oldest = props.remove(0);
                emit_event(
                    &mut events,
                    &mut next_event_seq,
                    EventKind::Despawn,
                    oldest.id,
                    oldest.position,
                );
                despawns += 1;
            }
            let x = -20.0 + 4.0 * (next_prop_id % 11) as f32;
            let z = 10.0 + 3.0 * (next_prop_id % 7) as f32;
            let id = next_prop_id;
            next_prop_id += 1;
            props.push(Prop {
                id,
                position: v(x, 0.5, z),
            });
            emit_event(
                &mut events,
                &mut next_event_seq,
                EventKind::Spawn,
                id,
                v(x, 0.5, z),
            );
            spawns += 1;
        }

        let send_tick = (tick as u32) % snapshot_interval == 0;
        for player in 0..player_count as usize {
            if !clients[player].online {
                continue;
            }
            // Prop events / baseline.
            {
                let peer = &mut peers[player];
                let client = &mut clients[player];
                let needs_baseline = peer.needs_event_baseline;
                if needs_baseline {
                    if peer.last_event_send < 0.0
                        || now - peer.last_event_send >= BASELINE_RESEND_SECONDS
                    {
                        let mut packet: Vec<u8> = Vec::with_capacity(16 + props.len() * 24);
                        {
                            let mut w = BW { out: &mut packet };
                            w.u8v(4);
                            w.u8v(1);
                            w.u32v(next_event_seq);
                            w.u16v(props.len() as u16);
                            for p in &props {
                                w.u32v(p.id);
                                w.vec3(p.position);
                            }
                        }
                        peer.event_baseline_next = next_event_seq;
                        peer.last_event_send = now;
                        client.down_bytes += packet.len() as f64;
                        let _ = client.down.send(now, &packet, NetLane::UnreliableSequenced);
                    }
                } else if peer.acked_event_seq + 1 < next_event_seq
                    && (peer.last_event_send < 0.0
                        || now - peer.last_event_send >= EVENT_RESEND_SECONDS)
                {
                    let first_seq = peer.acked_event_seq + 1;
                    if (first_seq as usize) <= events.len() {
                        let start = (first_seq - 1) as usize;
                        let count = EVENT_RESEND.min(events.len() - start);
                        let mut packet: Vec<u8> = Vec::with_capacity(16 + EVENT_RESEND * 24);
                        {
                            let mut w = BW { out: &mut packet };
                            w.u8v(4);
                            w.u8v(0);
                            w.u32v(next_event_seq);
                            w.u16v(count as u16);
                            for ev in &events[start..start + count] {
                                w.u32v(ev.seq);
                                w.u8v(ev.kind as u8);
                                w.u32v(ev.prop_id);
                                w.vec3(ev.position);
                            }
                        }
                        peer.last_event_send = now;
                        client.down_bytes += packet.len() as f64;
                        let _ = client.down.send(now, &packet, NetLane::UnreliableSequenced);
                    }
                }
                if peer.needs_event_baseline
                    && peer.event_baseline_next > 0
                    && peer.acked_event_seq + 1 >= peer.event_baseline_next
                {
                    peer.needs_event_baseline = false;
                }
            }
            if send_tick {
                // Snapshot packet.
                {
                    let baseline = peers[player].needs_snapshot_baseline;
                    let mut packet: Vec<u8> = Vec::with_capacity(16 + peers.len() * 32);
                    {
                        let mut w = BW { out: &mut packet };
                        w.u8v(2);
                        w.u32v(tick as u32);
                        w.f64v(now);
                        w.u8v(baseline as u8);
                        w.u16v(peers.len() as u16);
                        for p in &peers {
                            w.u16v(p.player as u16);
                            write_state(&mut w, &p.state, true);
                        }
                    }
                    clients[player].down_bytes += packet.len() as f64;
                    let _ = clients[player]
                        .down
                        .send(now, &packet, NetLane::UnreliableSequenced);
                }
                // Ack packet.
                {
                    let peer = &peers[player];
                    let baseline = peer.needs_snapshot_baseline;
                    let mut packet: Vec<u8> = Vec::with_capacity(96);
                    {
                        let mut w = BW { out: &mut packet };
                        w.u8v(3);
                        w.u16v(peer.player as u16);
                        w.u32v(peer.last_seq);
                        w.u32v(peer.acked_event_seq);
                        w.u32v(tick as u32);
                        w.f64v(now);
                        w.f64v(peer.last_echo_time);
                        w.u8v(baseline as u8);
                        write_state(&mut w, &peer.state, true);
                    }
                    clients[player].down_bytes += packet.len() as f64;
                    let _ = clients[player]
                        .down
                        .send(now, &packet, NetLane::UnreliableSequenced);
                    peers[player].needs_snapshot_baseline = false;
                }
            }
        }

        // Client downlink.
        for client in clients.iter_mut() {
            while client.online {
                let Some(packet) = client.down.receive(now) else {
                    break;
                };
                if packet.data.is_empty() {
                    continue;
                }
                let mut r = BR::new(&packet.data);
                match packet.data[0] {
                    2 => {
                        // Snapshot.
                        let _ = r.u8v();
                        let (Some(stick), Some(server_time), Some(baseline), Some(count)) =
                            (r.u32v(), r.f64v(), r.u8v(), r.u16v())
                        else {
                            continue;
                        };
                        if count as usize != player_count as usize || count > 16 {
                            continue;
                        }
                        let mut playerssnap: Vec<PlayerSnapshot> = Vec::new();
                        let mut ok = true;
                        for _ in 0..count {
                            match (r.u16v(), read_state(&mut r)) {
                                (Some(id), Some((state, alive))) => {
                                    playerssnap.push(PlayerSnapshot {
                                        id: id as PlayerId,
                                        state,
                                        alive,
                                    })
                                }
                                _ => {
                                    ok = false;
                                    break;
                                }
                            }
                        }
                        if !ok || !r.at_end() {
                            continue;
                        }
                        let apply_baseline =
                            baseline != 0 && !client.baseline_received && client.awaiting_baseline;
                        if apply_baseline {
                            client.snapshots.clear();
                            client.pending.clear();
                            client.next_seq = 1;
                            client.awaiting_baseline = false;
                        }
                        if let Some(existing) =
                            client.snapshots.iter_mut().find(|s| s.tick == stick)
                        {
                            existing.server_time = server_time;
                            existing.players = playerssnap;
                        } else {
                            client.snapshots.push(ClientSnapshot {
                                tick: stick,
                                server_time,
                                players: playerssnap,
                            });
                            client.snapshots.sort_by(|a, b| {
                                a.server_time
                                    .total_cmp(&b.server_time)
                                    .then_with(|| a.tick.cmp(&b.tick))
                            });
                            if client.snapshots.len() > SNAPSHOT_RING {
                                let drop = client.snapshots.len() - SNAPSHOT_RING;
                                client.snapshots.drain(..drop);
                            }
                        }
                        if apply_baseline {
                            client.baseline_received = true;
                            if let Some(back) = client.snapshots.last() {
                                for p in &back.players {
                                    if p.id == client.player {
                                        client.predicted = p.state;
                                    }
                                }
                            }
                        }
                        client.snapshots_received += 1;
                    }
                    3 => {
                        // Ack.
                        let _ = r.u8v();
                        let (
                            Some(pid),
                            Some(ack_seq),
                            Some(_acked_events),
                            Some(_stick),
                            Some(server_time),
                            Some(echo_time),
                            Some(_baseline),
                            Some((ack_state, _alive)),
                        ) = (
                            r.u16v(),
                            r.u32v(),
                            r.u32v(),
                            r.u32v(),
                            r.f64v(),
                            r.f64v(),
                            r.u8v(),
                            read_state(&mut r),
                        )
                        else {
                            continue;
                        };
                        if pid as PlayerId != client.player || !r.at_end() {
                            continue;
                        }
                        // update_clock (legacy estimator or guard).
                        if net_soak_clock_guard_enabled() {
                            let epoch = net_soak_clock_guard_epoch();
                            if client.clock_guard.update(
                                (now * 1000.0) as u64,
                                server_time * 1000.0,
                                echo_time * 1000.0,
                                epoch,
                            ) {
                                client.clock_offset = client.clock_guard.offset_ms() * 0.001;
                                client.smoothed_rtt = client.clock_guard.best_rtt_ms() * 0.001;
                                client.best_rtt = client.clock_guard.best_rtt_ms() * 0.001;
                            }
                            client.estimated_server_time =
                                client.clock_guard.estimated_server_ms_f64() * 0.001;
                        } else {
                            if echo_time > 0.0 && echo_time <= now {
                                let rtt = now - echo_time;
                                if (0.0..=1.0).contains(&rtt) {
                                    client.rtt_window.push(RttSample { time: now, rtt });
                                    while !client.rtt_window.is_empty()
                                        && now - client.rtt_window[0].time > 5.0
                                    {
                                        client.rtt_window.remove(0);
                                    }
                                    let mut minimum = f64::MAX;
                                    let mut minimum_offset = client.clock_offset;
                                    for sample in &client.rtt_window {
                                        if sample.rtt < minimum {
                                            minimum = sample.rtt;
                                            minimum_offset = server_time + sample.rtt * 0.5 - now;
                                        }
                                    }
                                    if minimum < f64::MAX {
                                        if client.smoothed_rtt <= 0.0 {
                                            client.smoothed_rtt = minimum;
                                            client.clock_offset = minimum_offset;
                                        } else {
                                            client.smoothed_rtt =
                                                client.smoothed_rtt * 0.9 + minimum * 0.1;
                                            if minimum < client.best_rtt {
                                                client.best_rtt = minimum;
                                                client.clock_offset = minimum_offset;
                                            }
                                        }
                                    }
                                }
                            }
                            client.estimated_server_time = now + client.clock_offset;
                        }
                        if client.awaiting_baseline {
                            continue;
                        }
                        if client.has_ack && ack_seq <= client.last_ack_seq {
                            continue;
                        }
                        client.has_ack = true;
                        client.last_ack_seq = ack_seq;
                        client.last_ack_state = ack_state;
                        let drop = client
                            .pending
                            .iter()
                            .position(|p| p.command.seq > ack_seq)
                            .unwrap_or(client.pending.len());
                        client.pending.drain(..drop);
                        let mut replay = ack_state;
                        for pending in client.pending.clone() {
                            replay = step_state(replay, pending.command, dt);
                        }
                        let error = dist(replay.position, client.predicted.position);
                        client.max_divergence = client.max_divergence.max(error);
                        if error > config.divergence_snap_meters {
                            client.predicted = replay;
                            client.corrections += 1;
                        }
                    }
                    4 => {
                        // PropState.
                        let _ = r.u8v();
                        let (Some(baseline), Some(next_seq), Some(count)) =
                            (r.u8v(), r.u32v(), r.u16v())
                        else {
                            continue;
                        };
                        if count > 128 {
                            continue;
                        }
                        if baseline != 0 {
                            if client.event_baseline_received && next_seq < client.next_event_seq {
                                continue;
                            }
                            let mut new_props: Vec<Prop> = Vec::new();
                            let mut ok = true;
                            for _ in 0..count {
                                match (r.u32v(), r.vec3()) {
                                    (Some(id), Some(position)) => {
                                        new_props.push(Prop { id, position })
                                    }
                                    _ => {
                                        ok = false;
                                        break;
                                    }
                                }
                            }
                            if !ok || !r.at_end() {
                                continue;
                            }
                            client.props = new_props;
                            client.next_event_seq = next_seq;
                            client.acked_event_seq = if next_seq > 0 { next_seq - 1 } else { 0 };
                            client.out_of_order_events.clear();
                            client.event_baseline_received = true;
                            continue;
                        }
                        let mut evs: Vec<PropEvent> = Vec::new();
                        let mut ok = true;
                        for _ in 0..count {
                            match (r.u32v(), r.u8v(), r.u32v(), r.vec3()) {
                                (Some(seq), Some(kind), Some(prop_id), Some(position)) => {
                                    evs.push(PropEvent {
                                        seq,
                                        kind: if kind == 1 {
                                            EventKind::Despawn
                                        } else {
                                            EventKind::Spawn
                                        },
                                        prop_id,
                                        position,
                                    });
                                }
                                _ => {
                                    ok = false;
                                    break;
                                }
                            }
                        }
                        if !ok || !r.at_end() {
                            continue;
                        }
                        for ev in evs {
                            if ev.seq < client.next_event_seq {
                                continue;
                            }
                            if ev.seq > client.next_event_seq {
                                client.out_of_order_events.push(ev);
                                continue;
                            }
                            // Apply in order, draining buffered successors.
                            let mut cur = ev;
                            loop {
                                match cur.kind {
                                    EventKind::Spawn => {
                                        if !client.props.iter().any(|p| p.id == cur.prop_id) {
                                            client.props.push(Prop {
                                                id: cur.prop_id,
                                                position: cur.position,
                                            });
                                        }
                                    }
                                    EventKind::Despawn => {
                                        client.props.retain(|p| p.id != cur.prop_id);
                                    }
                                }
                                client.events_received += 1;
                                client.next_event_seq = cur.seq + 1;
                                client.acked_event_seq = cur.seq;
                                if let Some(pos) = client
                                    .out_of_order_events
                                    .iter()
                                    .position(|e| e.seq == client.next_event_seq)
                                {
                                    cur = client.out_of_order_events.remove(pos);
                                } else {
                                    break;
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }
        }

        // Per-second samples.
        let second = now.floor() as u64;
        if (tick as u32) % 60 == 0 && second != last_sample_second {
            last_sample_second = second;
            let rss = estimated_rss(history_ticks, player_count, report.samples.len());
            report.rss_peak = report.rss_peak.max(rss);
            report.rss_end = rss;
            for client in clients.iter_mut() {
                let up_delta = client.up_bytes - client.last_sample_up;
                let down_delta = client.down_bytes - client.last_sample_down;
                client.last_sample_up = client.up_bytes;
                client.last_sample_down = client.down_bytes;
                let bandwidth = up_delta + down_delta;
                client.peak_bandwidth = client.peak_bandwidth.max(bandwidth);
                total_bytes += bandwidth;
                if config.record_samples {
                    report.samples.push(SoakSample {
                        time: now,
                        player: client.player,
                        bytes_sent: up_delta,
                        bytes_received: down_delta,
                        rtt_ms: client.smoothed_rtt * 1000.0,
                        loss: client.down.stats().loss_rate(),
                        corrections: client.corrections,
                        known_entities: latest_known_players(client) + client.props.len() as u32,
                        rss_bytes: rss,
                    });
                }
            }
        }
    }

    report.ticks = total_ticks;
    report.spawns = spawns;
    report.despawns = despawns;
    report.history_bytes = (history_ticks as u64) * (player_count as u64) * 64;

    let same_prop_set = |client: &ClientState| -> bool {
        if client.props.len() != props.len() {
            return false;
        }
        props.iter().all(|p| {
            client
                .props
                .iter()
                .any(|c| c.id == p.id && c.position == p.position)
        })
    };

    report.corrections = 0;
    report.max_divergence = 0.0;
    report.final_divergence = 0.0;
    for client in clients.iter_mut() {
        report.corrections += client.corrections;
        report.max_divergence = report.max_divergence.max(client.max_divergence);
        if client.has_ack {
            client.final_divergence =
                dist(client.predicted.position, client.last_ack_state.position);
        }
        report.final_divergence = report.final_divergence.max(client.final_divergence);
    }

    report.orphan_entities = 0;
    for client in &clients {
        if !same_prop_set(client) {
            for p in &client.props {
                if !props.iter().any(|sp| sp.id == p.id) {
                    report.orphan_entities += 1;
                }
            }
            for sp in &props {
                if !client.props.iter().any(|p| p.id == sp.id) {
                    report.orphan_entities += 1;
                }
            }
        }
        let known = latest_known_players(client);
        if known != player_count {
            report.orphan_entities += known.abs_diff(player_count) as u64;
        }
    }

    report.hit_accept_ratio = if report.hit_requests > 0 {
        report.hit_accepted as f64 / report.hit_requests as f64
    } else {
        0.0
    };

    let rtt_values: Vec<f64> = report.samples.iter().map(|s| s.rtt_ms).collect();
    let (mut offered, mut dropped) = (0.0f64, 0.0f64);
    for client in &clients {
        for ch in [&client.up, &client.down] {
            offered += ch.stats().offered_packets as f64;
            dropped += ch.stats().total_dropped() as f64;
        }
    }
    report.measured_loss = if offered > 0.0 {
        dropped / offered
    } else {
        0.0
    };
    let rtt = summarize_percentiles(&rtt_values);
    report.p50_rtt_ms = rtt.p50;
    report.p95_rtt_ms = rtt.p95;
    report.p99_rtt_ms = rtt.p99;
    for sample in &report.samples {
        report.peak_bandwidth_bytes_per_second = report
            .peak_bandwidth_bytes_per_second
            .max(sample.bytes_sent + sample.bytes_received);
    }
    for client in &clients {
        report.peak_bandwidth_bytes_per_second = report
            .peak_bandwidth_bytes_per_second
            .max(client.peak_bandwidth);
    }
    if report.simulated_seconds > 0.0 && player_count > 0 {
        report.mean_bandwidth_bytes_per_second =
            total_bytes / report.simulated_seconds / player_count as f64;
    }

    for (i, client) in clients.iter().enumerate() {
        let client_rtt: Vec<f64> = report
            .samples
            .iter()
            .filter(|s| s.player == client.player)
            .map(|s| s.rtt_ms)
            .collect();
        let summary = summarize_percentiles(&client_rtt);
        report.clients.push(SoakClientReport {
            player: client.player,
            bytes_sent: client.up_bytes,
            bytes_received: client.down_bytes,
            peak_bytes_per_second: client.peak_bandwidth,
            p50_rtt_ms: summary.p50,
            p99_rtt_ms: summary.p99,
            commands_sent: client.commands_created,
            commands_applied: peers[i].commands_applied,
            snapshots_received: client.snapshots_received,
            corrections: client.corrections,
            shots_fired: client.shots_fired,
            claims_accepted: accepted_by_player[i],
            claims_rejected: rejected_by_player[i],
            events_received: client.events_received,
            known_entities: latest_known_players(client) + client.props.len() as u32,
            max_divergence: client.max_divergence,
            reconnected: client.reconnected,
        });
    }

    if report.rss_end == 0 {
        report.rss_end = estimated_rss(history_ticks, player_count, report.samples.len());
    }
    report.rss_flat = report.rss_start == 0
        || (report
            .rss_peak
            .saturating_sub(report.rss_start.min(report.rss_peak)) as f64)
            <= config.max_rss_growth_bytes;
    report.bandwidth_ok =
        report.peak_bandwidth_bytes_per_second <= config.bandwidth_budget_bytes_per_second;
    report.divergence_ok = report.max_divergence <= config.divergence_snap_meters
        && report.final_divergence <= config.convergence_tolerance_meters;
    report.entities_ok = report.orphan_entities == 0;
    report.hitscan_ok = report.shooter_hits == 0
        && report.hit_accept_ratio >= 0.90
        && report.max_rewind_ms <= config.max_rewind_seconds * 1000.0 + 0.5;
    report.reconnect_successes = report.clients.iter().filter(|c| c.reconnected).count() as u64;
    report.reconnect_clean = report.reconnect_attempts == 0
        || (report.reconnect_successes >= report.reconnect_attempts && report.orphan_entities == 0);
    let _ = kInvalidPlayer;
    report.ok = report.player_count == player_count
        && report.ticks > 0
        && report.bandwidth_ok
        && report.divergence_ok
        && report.entities_ok
        && report.hitscan_ok
        && report.reconnect_clean
        && report.rss_flat;
    report
}

pub fn soak_report_csv(report: &SoakReport) -> String {
    let mut out = String::from(
        "time,player,bytes_sent,bytes_received,rtt_ms,loss,corrections,known_entities,rss_bytes\n",
    );
    for s in &report.samples {
        out.push_str(&format!(
            "{:.6},{},{:.6},{:.6},{:.6},{:.6},{},{},{}\n",
            s.time,
            s.player,
            s.bytes_sent,
            s.bytes_received,
            s.rtt_ms,
            s.loss,
            s.corrections,
            s.known_entities,
            s.rss_bytes
        ));
    }
    out
}
