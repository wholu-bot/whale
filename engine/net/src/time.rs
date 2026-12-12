//! Server-clock estimation and snapshot interpolation.
//! Ported from `NetTime.h/.cpp` (the soak clock guard in the header is a
//! test-harness seam and is not carried over).

use crate::types::{CharacterState, Quat};

#[derive(Clone, Copy, Debug)]
struct Sample {
    client_recv_us: u64,
    offset_us: u64,
    rtt_us: u64,
}

pub struct NetClockEstimator {
    window_us: u64,
    capacity: usize,
    samples: Vec<Sample>,
    offset_us: u64,
    best_rtt_us: u64,
    accepted_samples: u64,
    have_sample: bool,
}

impl Default for NetClockEstimator {
    fn default() -> Self {
        Self::new(5_000_000, 32)
    }
}

impl NetClockEstimator {
    #[must_use]
    pub fn new(window_us: u64, capacity: usize) -> Self {
        Self {
            window_us: if window_us == 0 { 1_000_000 } else { window_us },
            capacity: capacity.max(1),
            samples: Vec::new(),
            offset_us: 0,
            best_rtt_us: 0,
            accepted_samples: 0,
            have_sample: false,
        }
    }

    pub fn sample(&mut self, server_time_us: u64, client_recv_us: u64, rtt_us: u64) {
        // The server timestamp is valid on the two-way midpoint; using the
        // receive instant would bias the estimate by half an RTT.
        let half_rtt = rtt_us / 2;
        let midpoint = client_recv_us.saturating_sub(half_rtt);
        let offset = server_time_us.saturating_sub(midpoint);
        self.samples.push(Sample {
            client_recv_us,
            offset_us: offset,
            rtt_us,
        });
        self.accepted_samples += 1;
        let cutoff = client_recv_us.saturating_sub(self.window_us);
        self.samples
            .retain(|sample| sample.client_recv_us >= cutoff);
        if self.samples.len() > self.capacity {
            let drop = self.samples.len() - self.capacity;
            self.samples.drain(..drop);
        }
        // Lowest RTT wins; ties prefer the newest sample.
        if let Some(best) = self
            .samples
            .iter()
            .max_by_key(|sample| (std::cmp::Reverse(sample.rtt_us), sample.client_recv_us))
        {
            // max_by_key with Reverse picks the smallest RTT; among equals the
            // last maximal element wins in iterator order for our key tuple
            // only if client_recv differs — fall back to a explicit scan:
            let mut best_sample = best;
            for candidate in &self.samples {
                if candidate.rtt_us <= best_sample.rtt_us {
                    best_sample = candidate;
                }
            }
            self.offset_us = best_sample.offset_us;
            self.best_rtt_us = best_sample.rtt_us;
            self.have_sample = true;
        }
    }

    pub fn reset(&mut self) {
        self.samples.clear();
        self.offset_us = 0;
        self.best_rtt_us = 0;
        self.accepted_samples = 0;
        self.have_sample = false;
    }

    #[must_use]
    pub fn estimate_server_time(&self, client_now_us: u64) -> u64 {
        if !self.have_sample {
            client_now_us
        } else {
            client_now_us.wrapping_add(self.offset_us)
        }
    }

    #[must_use]
    pub fn offset_us(&self) -> u64 {
        self.offset_us
    }

    #[must_use]
    pub fn best_rtt_us(&self) -> u64 {
        self.best_rtt_us
    }

    #[must_use]
    pub fn samples(&self) -> u64 {
        self.accepted_samples
    }

    #[must_use]
    pub fn valid(&self) -> bool {
        self.have_sample
    }
}

#[derive(Clone, Debug)]
struct Entry {
    time_us: u64,
    state: CharacterState,
}

/// Buffers authoritative states and samples them at a delayed playback time.
/// Requests outside the buffer clamp instead of extrapolating.
pub struct NetInterpolator {
    entries: Vec<Entry>,
    capacity: usize,
    head: usize,
    count: usize,
}

impl Default for NetInterpolator {
    fn default() -> Self {
        Self::new(8)
    }
}

impl NetInterpolator {
    #[must_use]
    pub fn new(capacity: usize) -> Self {
        let capacity = capacity.max(1);
        Self {
            entries: vec![
                Entry {
                    time_us: 0,
                    state: CharacterState::default(),
                };
                capacity
            ],
            capacity,
            head: 0,
            count: 0,
        }
    }

    pub fn reset(&mut self) {
        self.head = 0;
        self.count = 0;
    }

    pub fn push(&mut self, server_time_us: u64, state: CharacterState) -> bool {
        if self.count > 0 {
            let newest = (self.head + self.count - 1) % self.capacity;
            if server_time_us <= self.entries[newest].time_us {
                return false;
            }
        }
        if self.count < self.capacity {
            let slot = (self.head + self.count) % self.capacity;
            self.entries[slot] = Entry {
                time_us: server_time_us,
                state,
            };
            self.count += 1;
            return true;
        }
        self.entries[self.head] = Entry {
            time_us: server_time_us,
            state,
        };
        self.head = (self.head + 1) % self.capacity;
        true
    }

    #[must_use]
    pub fn sample(&self, playback_time_us: u64) -> Option<CharacterState> {
        if self.count == 0 {
            return None;
        }
        if playback_time_us <= self.entries[self.head].time_us {
            return Some(self.entries[self.head].state.clone());
        }
        let newest_index = (self.head + self.count - 1) % self.capacity;
        if playback_time_us >= self.entries[newest_index].time_us {
            return Some(self.entries[newest_index].state.clone());
        }
        for index in 0..self.count.saturating_sub(1) {
            let a = (self.head + index) % self.capacity;
            let b = (self.head + index + 1) % self.capacity;
            let (start, end) = (self.entries[a].time_us, self.entries[b].time_us);
            if playback_time_us >= start && playback_time_us <= end {
                let span = (end - start) as f32;
                let t = if span > 0.0 {
                    (playback_time_us - start) as f32 / span
                } else {
                    0.0
                };
                let from = &self.entries[a].state;
                let to = &self.entries[b].state;
                let mut out = to.clone();
                out.position = lerp3(from.position, to.position, t);
                out.linear_velocity = lerp3(from.linear_velocity, to.linear_velocity, t);
                out.ground_velocity = lerp3(from.ground_velocity, to.ground_velocity, t);
                out.rotation = Quat::slerp(from.rotation, to.rotation, t);
                return Some(out);
            }
        }
        Some(self.entries[newest_index].state.clone())
    }

    #[must_use]
    pub fn size(&self) -> usize {
        self.count
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    #[must_use]
    pub fn newest_time_us(&self) -> u64 {
        if self.count == 0 {
            0
        } else {
            self.entries[(self.head + self.count - 1) % self.capacity].time_us
        }
    }

    #[must_use]
    pub fn oldest_time_us(&self) -> u64 {
        if self.count == 0 {
            0
        } else {
            self.entries[self.head].time_us
        }
    }
}

fn lerp3(a: crate::types::Vec3, b: crate::types::Vec3, t: f32) -> crate::types::Vec3 {
    crate::types::Vec3 {
        x: a.x + (b.x - a.x) * t,
        y: a.y + (b.y - a.y) * t,
        z: a.z + (b.z - a.z) * t,
    }
}
