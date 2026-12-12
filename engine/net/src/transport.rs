//! Datagram transport boundary and the in-process loopback network.
//! Ported from `NetTransport.h` and `NetLoopback.h` / `LoopbackTransport.cpp`.
//! The loopback is a virtual-clock network: `poll(now_us)` advances time and
//! delivers due packets, `send` schedules by the outbound link config
//! (latency, jitter, loss, duplication, reordering, bandwidth), and a fixed
//! call sequence with a fixed seed replays byte-identically.

use std::collections::{HashMap, VecDeque};
use std::sync::{Arc, Mutex};

use crate::types::{ChannelId, NetConnectionId, TransportAddress, kDefaultMtu, kInvalidConnection};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransportEventType {
    Connected = 0,
    Disconnected = 1,
    Message = 2,
}

#[derive(Clone, Debug)]
pub struct TransportEvent {
    pub ty: TransportEventType,
    pub connection: NetConnectionId,
    pub remote: TransportAddress,
    pub channel: ChannelId,
    pub data: Vec<u8>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct TransportStats {
    pub bytes_sent: u64,
    pub bytes_received: u64,
    pub packets_sent: u64,
    pub packets_received: u64,
    pub packets_dropped: u64,
    pub packets_duplicated: u64,
    pub packets_too_large: u64,
}

pub trait NetTransport {
    fn listen(&mut self, port: u16) -> bool;
    fn connect(&mut self, remote: TransportAddress) -> NetConnectionId;
    fn disconnect(&mut self, connection: NetConnectionId);
    fn send(&mut self, connection: NetConnectionId, channel: ChannelId, bytes: &[u8]) -> bool;
    fn poll(&mut self, now_us: u64);
    fn receive(&mut self) -> Option<TransportEvent>;
    fn local_address(&self) -> TransportAddress;
    fn stats(&self) -> TransportStats;
}

#[derive(Clone, Copy, Debug)]
pub struct LoopbackConfig {
    pub latency_ms: u32,
    pub jitter_ms: u32,
    pub loss_percent: u32,
    pub duplicate_percent: u32,
    pub reorder_percent: u32,
    pub reorder_extra_ms: u32,
    pub bandwidth_bytes_per_second: u32,
    pub mtu: u32,
    pub seed: u32,
}

impl Default for LoopbackConfig {
    fn default() -> Self {
        Self {
            latency_ms: 0,
            jitter_ms: 0,
            loss_percent: 0,
            duplicate_percent: 0,
            reorder_percent: 0,
            reorder_extra_ms: 0,
            bandwidth_bytes_per_second: 0,
            mtu: kDefaultMtu as u32,
            seed: 1,
        }
    }
}

fn next_random(state: &mut u64) -> u64 {
    // xorshift64*
    let mut x = *state;
    if x == 0 {
        x = 0x9E37_79B9_7F4A_7C15;
    }
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *state = x;
    x.wrapping_mul(0x2545_F491_4F6C_DD1D)
}

fn below(state: &mut u64, bound: u64) -> u64 {
    if bound == 0 {
        0
    } else {
        next_random(state) % bound
    }
}

struct Endpoint {
    port: u16,
    config: LoopbackConfig,
    rng: u64,
    next_connection: NetConnectionId,
    connections: HashMap<NetConnectionId, TransportAddress>,
    by_remote: HashMap<TransportAddress, NetConnectionId>,
    inbox: VecDeque<TransportEvent>,
    stats: TransportStats,
    tokens: f64,
    last_refill_us: u64,
}

struct Scheduled {
    deliver_us: u64,
    order: u64,
    destination_port: u16,
    event: TransportEvent,
}

#[derive(Default)]
struct NetworkInner {
    now_us: u64,
    endpoints: HashMap<u16, Arc<Mutex<Endpoint>>>,
    scheduled: Vec<Scheduled>,
    next_order: u64,
}

pub struct LoopbackNetwork {
    inner: Arc<Mutex<NetworkInner>>,
}

impl Default for LoopbackNetwork {
    fn default() -> Self {
        Self::new(1)
    }
}

impl LoopbackNetwork {
    #[must_use]
    pub fn new(_seed: u32) -> Self {
        Self {
            inner: Arc::new(Mutex::new(NetworkInner::default())),
        }
    }

    #[must_use]
    pub fn create_transport(&self, outbound: LoopbackConfig) -> LoopbackTransport {
        let seed = u64::from(outbound.seed).wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
        LoopbackTransport {
            network: Arc::clone(&self.inner),
            endpoint: Arc::new(Mutex::new(Endpoint {
                port: 0,
                config: outbound,
                rng: seed,
                next_connection: 1,
                connections: HashMap::new(),
                by_remote: HashMap::new(),
                inbox: VecDeque::new(),
                stats: TransportStats::default(),
                tokens: f64::INFINITY,
                last_refill_us: 0,
            })),
        }
    }
}

pub struct LoopbackTransport {
    network: Arc<Mutex<NetworkInner>>,
    endpoint: Arc<Mutex<Endpoint>>,
}

impl LoopbackTransport {
    fn local_port(&self) -> u16 {
        self.endpoint.lock().expect("endpoint lock poisoned").port
    }

    fn queue_inbox(&self, event: TransportEvent) {
        self.endpoint
            .lock()
            .expect("endpoint lock poisoned")
            .inbox
            .push_back(event);
    }
}

impl NetTransport for LoopbackTransport {
    fn listen(&mut self, port: u16) -> bool {
        let mut inner = self.network.lock().expect("network lock poisoned");
        if let Some(existing) = inner.endpoints.get(&port) {
            if !Arc::ptr_eq(existing, &self.endpoint) {
                return false;
            }
        }
        self.endpoint.lock().expect("endpoint lock poisoned").port = port;
        inner.endpoints.insert(port, Arc::clone(&self.endpoint));
        true
    }

    fn connect(&mut self, remote: TransportAddress) -> NetConnectionId {
        let destination = {
            let inner = self.network.lock().expect("network lock poisoned");
            inner.endpoints.get(&remote.port).cloned()
        };
        let Some(destination) = destination else {
            return kInvalidConnection;
        };
        // A client endpoint that never called listen() gets an ephemeral
        // port, mirroring a real socket binding on first connect.
        if self.local_port() == 0 {
            let mut inner = self.network.lock().expect("network lock poisoned");
            let mut chosen = 40_000u16;
            while inner.endpoints.contains_key(&chosen) {
                chosen += 1;
            }
            self.endpoint.lock().expect("endpoint lock poisoned").port = chosen;
            inner.endpoints.insert(chosen, Arc::clone(&self.endpoint));
        }
        let local_port = self.local_port();
        let (local_id, remote_id) = {
            let mut mine = self.endpoint.lock().expect("endpoint lock poisoned");
            let local_id = mine.next_connection;
            mine.next_connection += 1;
            mine.connections.insert(local_id, remote);
            mine.by_remote.insert(remote, local_id);
            let mut theirs = destination.lock().expect("endpoint lock poisoned");
            let remote_id = theirs.next_connection;
            theirs.next_connection += 1;
            theirs
                .connections
                .insert(remote_id, TransportAddress::loopback(local_port));
            theirs
                .by_remote
                .insert(TransportAddress::loopback(local_port), remote_id);
            (local_id, remote_id)
        };
        self.queue_inbox(TransportEvent {
            ty: TransportEventType::Connected,
            connection: local_id,
            remote,
            channel: ChannelId::Unreliable,
            data: Vec::new(),
        });
        destination
            .lock()
            .expect("endpoint lock poisoned")
            .inbox
            .push_back(TransportEvent {
                ty: TransportEventType::Connected,
                connection: remote_id,
                remote: TransportAddress::loopback(local_port),
                channel: ChannelId::Unreliable,
                data: Vec::new(),
            });
        local_id
    }

    fn disconnect(&mut self, connection: NetConnectionId) {
        let remote = {
            let mut mine = self.endpoint.lock().expect("endpoint lock poisoned");
            let Some(remote) = mine.connections.remove(&connection) else {
                return;
            };
            mine.by_remote.remove(&remote);
            remote
        };
        self.queue_inbox(TransportEvent {
            ty: TransportEventType::Disconnected,
            connection,
            remote,
            channel: ChannelId::Unreliable,
            data: Vec::new(),
        });
        let inner = self.network.lock().expect("network lock poisoned");
        if let Some(peer) = inner.endpoints.get(&remote.port) {
            let mut peer_ep = peer.lock().expect("endpoint lock poisoned");
            if let Some(peer_id) = peer_ep
                .by_remote
                .remove(&TransportAddress::loopback(self.local_port()))
            {
                peer_ep.connections.remove(&peer_id);
                peer_ep.inbox.push_back(TransportEvent {
                    ty: TransportEventType::Disconnected,
                    connection: peer_id,
                    remote: TransportAddress::loopback(self.local_port()),
                    channel: ChannelId::Unreliable,
                    data: Vec::new(),
                });
            }
        }
    }

    fn send(&mut self, connection: NetConnectionId, channel: ChannelId, bytes: &[u8]) -> bool {
        let (remote, config, local_port) = {
            let endpoint = self.endpoint.lock().expect("endpoint lock poisoned");
            let Some(remote) = endpoint.connections.get(&connection).copied() else {
                return false;
            };
            (remote, endpoint.config, endpoint.port)
        };
        if bytes.len() as u32 > config.mtu && config.mtu != 0 {
            self.endpoint
                .lock()
                .expect("endpoint lock poisoned")
                .stats
                .packets_too_large += 1;
            return false;
        }
        let now = self.network.lock().expect("network lock poisoned").now_us;
        // Loss / duplication / jitter / reorder draws, seeded per endpoint.
        let (delay_us, duplicate) = {
            let mut endpoint = self.endpoint.lock().expect("endpoint lock poisoned");
            if config.loss_percent > 0
                && below(&mut endpoint.rng, 100) < u64::from(config.loss_percent)
            {
                endpoint.stats.packets_dropped += 1;
                return true; // accepted by the sender, lost on the wire
            }
            let mut delay = u64::from(config.latency_ms) * 1000;
            if config.jitter_ms > 0 {
                let span = u64::from(config.jitter_ms) * 1000;
                let draw = below(&mut endpoint.rng, 2 * span + 1) as i64 - span as i64;
                delay = (delay as i64 + draw).max(0) as u64;
            }
            if config.reorder_percent > 0
                && below(&mut endpoint.rng, 100) < u64::from(config.reorder_percent)
            {
                delay += u64::from(config.reorder_extra_ms) * 1000;
            }
            let duplicate = config.duplicate_percent > 0
                && below(&mut endpoint.rng, 100) < u64::from(config.duplicate_percent);
            endpoint.stats.packets_sent += 1;
            endpoint.stats.bytes_sent += bytes.len() as u64;

            // Bandwidth token bucket: delay rather than drop.
            if config.bandwidth_bytes_per_second > 0 {
                let elapsed = now.saturating_sub(endpoint.last_refill_us);
                if elapsed > 0 {
                    endpoint.tokens = (endpoint.tokens
                        + elapsed as f64 * f64::from(config.bandwidth_bytes_per_second) / 1e6)
                        .min(f64::from(config.bandwidth_bytes_per_second));
                    endpoint.last_refill_us = now;
                }
                if endpoint.tokens.is_infinite() {
                    // Starts full on first use.
                    endpoint.tokens = f64::from(config.bandwidth_bytes_per_second);
                }
                let deficit = (bytes.len() as f64 - endpoint.tokens).max(0.0);
                if deficit > 0.0 {
                    delay += (deficit * 1e6 / f64::from(config.bandwidth_bytes_per_second)) as u64;
                }
                endpoint.tokens -= bytes.len() as f64;
            }
            (delay, duplicate)
        };
        let remote_id = {
            let inner = self.network.lock().expect("network lock poisoned");
            inner.endpoints.get(&remote.port).and_then(|peer| {
                peer.lock()
                    .expect("endpoint lock poisoned")
                    .by_remote
                    .get(&TransportAddress::loopback(local_port))
                    .copied()
            })
        };
        let Some(remote_id) = remote_id else {
            return false;
        };
        let make_event = |extra_delay: u64| {
            let mut inner = self.network.lock().expect("network lock poisoned");
            let order = inner.next_order;
            inner.next_order += 1;
            inner.scheduled.push(Scheduled {
                deliver_us: now + delay_us + extra_delay,
                order,
                destination_port: remote.port,
                event: TransportEvent {
                    ty: TransportEventType::Message,
                    connection: remote_id,
                    remote: TransportAddress::loopback(local_port),
                    channel,
                    data: bytes.to_vec(),
                },
            });
        };
        make_event(0);
        if duplicate {
            self.endpoint
                .lock()
                .expect("endpoint lock poisoned")
                .stats
                .packets_duplicated += 1;
            make_event(1000);
        }
        true
    }

    fn poll(&mut self, now_us: u64) {
        let mut due: Vec<Scheduled> = Vec::new();
        {
            let mut inner = self.network.lock().expect("network lock poisoned");
            if now_us > inner.now_us {
                inner.now_us = now_us;
            }
            let now = inner.now_us;
            let mut remaining = Vec::with_capacity(inner.scheduled.len());
            for packet in inner.scheduled.drain(..) {
                if packet.deliver_us <= now {
                    due.push(packet);
                } else {
                    remaining.push(packet);
                }
            }
            inner.scheduled = remaining;
        }
        due.sort_by_key(|packet| (packet.deliver_us, packet.order));
        for packet in due {
            let inner = self.network.lock().expect("network lock poisoned");
            let destination = inner.endpoints.get(&packet.destination_port).cloned();
            drop(inner);
            if let Some(destination) = destination {
                let mut endpoint = destination.lock().expect("endpoint lock poisoned");
                endpoint.stats.packets_received += 1;
                endpoint.stats.bytes_received += packet.event.data.len() as u64;
                endpoint.inbox.push_back(packet.event);
            }
        }
    }

    fn receive(&mut self) -> Option<TransportEvent> {
        self.endpoint
            .lock()
            .expect("endpoint lock poisoned")
            .inbox
            .pop_front()
    }

    fn local_address(&self) -> TransportAddress {
        TransportAddress::loopback(self.local_port())
    }

    fn stats(&self) -> TransportStats {
        self.endpoint.lock().expect("endpoint lock poisoned").stats
    }
}
