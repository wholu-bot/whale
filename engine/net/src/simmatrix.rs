//! Deterministic CI network emulation, ported exactly from
//! `NetSimMatrix.h/.cpp` (SplitMix64, token-bucket bandwidth, delayed
//! queue released by the virtual clock; no threads or wall clock).

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetSimProfile {
    pub name: &'static str,
    pub latency_ms: f64,
    pub jitter_ms: f64,
    pub loss: f64,
    pub duplication: f64,
    pub reorder: f64,
    pub bandwidth_bytes_per_second: f64,
}
impl Default for NetSimProfile {
    fn default() -> Self {
        Self {
            name: "lan",
            latency_ms: 5.0,
            jitter_ms: 0.0,
            loss: 0.0,
            duplication: 0.0,
            reorder: 0.0,
            bandwidth_bytes_per_second: 0.0,
        }
    }
}

pub const K_NET_SIM_PROFILES: [NetSimProfile; 5] = [
    NetSimProfile {
        name: "lan-5ms-0",
        latency_ms: 5.0,
        jitter_ms: 0.0,
        loss: 0.0,
        duplication: 0.0,
        reorder: 0.0,
        bandwidth_bytes_per_second: 0.0,
    },
    NetSimProfile {
        name: "broadband-60ms-1",
        latency_ms: 60.0,
        jitter_ms: 5.0,
        loss: 0.01,
        duplication: 0.0,
        reorder: 0.0,
        bandwidth_bytes_per_second: 0.0,
    },
    NetSimProfile {
        name: "bad-150ms-5",
        latency_ms: 150.0,
        jitter_ms: 15.0,
        loss: 0.05,
        duplication: 0.01,
        reorder: 0.02,
        bandwidth_bytes_per_second: 0.0,
    },
    NetSimProfile {
        name: "worst-300ms-10",
        latency_ms: 300.0,
        jitter_ms: 30.0,
        loss: 0.10,
        duplication: 0.02,
        reorder: 0.05,
        bandwidth_bytes_per_second: 0.0,
    },
    NetSimProfile {
        name: "soak-100ms-rtt-2",
        latency_ms: 50.0,
        jitter_ms: 5.0,
        loss: 0.02,
        duplication: 0.0,
        reorder: 0.01,
        bandwidth_bytes_per_second: 0.0,
    },
];
pub const K_NET_SIM_PROFILE_COUNT: usize = 5;
pub fn find_net_sim_profile(name: &str) -> Option<&'static NetSimProfile> {
    K_NET_SIM_PROFILES.iter().find(|p| p.name == name)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum NetLane {
    Reliable = 0,
    #[default]
    UnreliableSequenced = 1,
}

#[derive(Clone, Copy, Debug)]
pub struct SplitMix64 {
    state: u64,
}
impl Default for SplitMix64 {
    fn default() -> Self {
        Self::new(0x9E3779B97F4A7C15)
    }
}
impl SplitMix64 {
    pub fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 { 0x9E3779B97F4A7C15 } else { seed },
        }
    }
    // Mirrors the C++ SplitMix64::next API (not an Iterator).
    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E3779B97F4A7C15);
        let mut v = self.state;
        v = (v ^ (v >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
        v = (v ^ (v >> 27)).wrapping_mul(0x94D049BB133111EB);
        v ^ (v >> 31)
    }
    pub fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 * (1.0 / 9007199254740992.0)
    }
}

#[derive(Clone, Debug, Default)]
pub struct NetSimPacket {
    pub data: Vec<u8>,
    pub delivery_time: f64,
    pub sequence: u64,
    pub lane: NetLane,
    pub duplicate: bool,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct NetSimStats {
    pub offered_packets: u64,
    pub sent_copies: u64,
    pub dropped_loss: u64,
    pub dropped_bandwidth: u64,
    pub dropped_oversize: u64,
    pub dropped_queue_full: u64,
    pub duplicated: u64,
    pub reordered: u64,
    pub bytes_offered: u64,
    pub bytes_sent: u64,
    pub received_packets: u64,
    pub received_bytes: u64,
    pub duplicate_deliveries: u64,
    pub out_of_order_deliveries: u64,
}
impl NetSimStats {
    pub fn loss_rate(&self) -> f64 {
        if self.offered_packets == 0 {
            0.0
        } else {
            (self.dropped_loss
                + self.dropped_bandwidth
                + self.dropped_oversize
                + self.dropped_queue_full) as f64
                / self.offered_packets as f64
        }
    }
    pub fn total_dropped(&self) -> u64 {
        self.dropped_loss + self.dropped_bandwidth + self.dropped_oversize + self.dropped_queue_full
    }
}

const REORDER_EXTRA_SECONDS: f64 = 0.030;
const MAX_QUEUED_PACKETS: usize = 8192;
fn clamp01(v: f64) -> f64 {
    if !v.is_finite() {
        0.0
    } else {
        v.clamp(0.0, 1.0)
    }
}

#[derive(Clone, Debug)]
struct Delayed {
    data: Vec<u8>,
    delivery_time: f64,
    sequence: u64,
    lane: NetLane,
    duplicate: bool,
}

#[derive(Clone, Debug)]
pub struct NetSimChannel {
    profile: NetSimProfile,
    random: SplitMix64,
    queue: Vec<Delayed>,
    stats: NetSimStats,
    next_sequence: u64,
    last_delivered_sequence: u64,
    tokens: f64,
    last_refill_time: f64,
    has_refill_time: bool,
}
impl Default for NetSimChannel {
    fn default() -> Self {
        Self::new(NetSimProfile::default(), 0x9E3779B97F4A7C15)
    }
}
impl NetSimChannel {
    pub const K_MAX_PAYLOAD: usize = 1200;
    pub fn new(profile: NetSimProfile, seed: u64) -> Self {
        let mut ch = Self {
            profile: NetSimProfile::default(),
            random: SplitMix64::default(),
            queue: Vec::new(),
            stats: NetSimStats::default(),
            next_sequence: 0,
            last_delivered_sequence: 0,
            tokens: 0.0,
            last_refill_time: 0.0,
            has_refill_time: false,
        };
        ch.reset(profile, seed);
        ch
    }
    pub fn reset(&mut self, profile: NetSimProfile, seed: u64) {
        self.profile = profile;
        self.profile.latency_ms = if profile.latency_ms.is_finite() {
            profile.latency_ms.max(0.0)
        } else {
            0.0
        };
        self.profile.jitter_ms = if profile.jitter_ms.is_finite() {
            profile.jitter_ms.max(0.0)
        } else {
            0.0
        };
        self.profile.loss = clamp01(profile.loss);
        self.profile.duplication = clamp01(profile.duplication);
        self.profile.reorder = clamp01(profile.reorder);
        self.profile.bandwidth_bytes_per_second = if profile.bandwidth_bytes_per_second.is_finite()
        {
            profile.bandwidth_bytes_per_second.max(0.0)
        } else {
            0.0
        };
        self.random = SplitMix64::new(seed);
        self.queue.clear();
        self.stats = NetSimStats::default();
        self.next_sequence = 1;
        self.last_delivered_sequence = 0;
        self.tokens = 0.0;
        self.last_refill_time = 0.0;
        self.has_refill_time = false;
    }
    fn refill_tokens(&mut self, now: f64) {
        if self.profile.bandwidth_bytes_per_second <= 0.0 {
            return;
        }
        let capacity =
            (self.profile.bandwidth_bytes_per_second * 0.1).max(Self::K_MAX_PAYLOAD as f64);
        if !self.has_refill_time || now < self.last_refill_time {
            self.tokens = capacity;
            self.last_refill_time = now;
            self.has_refill_time = true;
            return;
        }
        let elapsed = now - self.last_refill_time;
        self.tokens = capacity.min(self.tokens + self.profile.bandwidth_bytes_per_second * elapsed);
        self.last_refill_time = now;
    }
    pub fn send(&mut self, now: f64, data: &[u8], lane: NetLane) -> Option<u64> {
        if data.is_empty() || !now.is_finite() {
            return None;
        }
        self.stats.offered_packets += 1;
        self.stats.bytes_offered += data.len() as u64;
        if data.len() > Self::K_MAX_PAYLOAD {
            self.stats.dropped_oversize += 1;
            return None;
        }
        if self.queue.len() >= MAX_QUEUED_PACKETS {
            self.stats.dropped_queue_full += 1;
            return None;
        }
        if self.profile.bandwidth_bytes_per_second > 0.0 {
            self.refill_tokens(now);
            if (data.len() as f64) > self.tokens {
                self.stats.dropped_bandwidth += 1;
                return None;
            }
            self.tokens -= data.len() as f64;
        }
        if self.random.unit() < self.profile.loss {
            self.stats.dropped_loss += 1;
            return None;
        }
        let sequence = self.next_sequence;
        self.next_sequence += 1;
        let copies = if self.random.unit() < self.profile.duplication {
            2
        } else {
            1
        };
        if copies == 2 {
            self.stats.duplicated += 1;
        }
        for copy in 0..copies {
            if self.queue.len() >= MAX_QUEUED_PACKETS {
                self.stats.dropped_queue_full += 1;
                break;
            }
            let mut delay = self.profile.latency_ms * 0.001;
            if self.profile.jitter_ms > 0.0 {
                delay += (self.random.unit() * 2.0 - 1.0) * self.profile.jitter_ms * 0.001;
            }
            if self.random.unit() < self.profile.reorder {
                delay += self.random.unit() * REORDER_EXTRA_SECONDS;
                self.stats.reordered += 1;
            }
            if delay < 0.0 {
                delay = 0.0;
            }
            self.queue.push(Delayed {
                data: data.to_vec(),
                delivery_time: now + delay,
                sequence,
                lane,
                duplicate: copy != 0,
            });
            self.stats.sent_copies += 1;
            self.stats.bytes_sent += data.len() as u64;
        }
        Some(sequence)
    }
    pub fn receive(&mut self, now: f64) -> Option<NetSimPacket> {
        if !now.is_finite() || self.queue.is_empty() {
            return None;
        }
        let mut best = 0usize;
        for i in 1..self.queue.len() {
            let (cand, cur) = (&self.queue[i], &self.queue[best]);
            if cand.delivery_time < cur.delivery_time
                || (cand.delivery_time == cur.delivery_time && cand.sequence < cur.sequence)
            {
                best = i;
            }
        }
        let packet = self.queue.remove(best);
        if packet.delivery_time > now {
            // Not due yet: put it back at the same slot.
            self.queue.insert(best, packet);
            return None;
        }
        if packet.sequence == self.last_delivered_sequence && packet.duplicate {
            self.stats.duplicate_deliveries += 1;
        } else if packet.sequence < self.last_delivered_sequence {
            self.stats.out_of_order_deliveries += 1;
        }
        self.last_delivered_sequence = self.last_delivered_sequence.max(packet.sequence);
        self.stats.received_packets += 1;
        self.stats.received_bytes += packet.data.len() as u64;
        Some(NetSimPacket {
            data: packet.data,
            delivery_time: packet.delivery_time,
            sequence: packet.sequence,
            lane: packet.lane,
            duplicate: packet.duplicate,
        })
    }
    pub fn profile(&self) -> &NetSimProfile {
        &self.profile
    }
    pub fn stats(&self) -> &NetSimStats {
        &self.stats
    }
    pub fn pending(&self) -> usize {
        self.queue.len()
    }
    pub fn clear(&mut self) {
        self.queue.clear();
        self.last_delivered_sequence = 0;
        self.has_refill_time = false;
        self.tokens = 0.0;
    }
}
