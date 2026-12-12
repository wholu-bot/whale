//! Sequenced reliable/unreliable connection over a datagram transport.
//! Ported from `NetConnection.h/.cpp` (core path: ack bitfield over the
//! reliable channel, ordered reliable delivery with retransmission under a
//! congestion window, Jacobson RTT/RTO, bounded receive backlog with
//! drop-oldest). The opt-in send-margin gate is included as a pure send
//! gate; overflow-observer diagnostics are not carried over.
//!
//! The transport is passed per call instead of held by reference, so a
//! session can own both without borrow gymnastics.

use std::collections::{BTreeMap, VecDeque};

use crate::packet::{
    PACKET_FLAG_ACK_ONLY, PACKET_FLAG_RELIABLE, PacketHeader, decode_packet, encode_packet,
    has_packet_flag,
};
use crate::transport::{NetTransport, TransportEvent, TransportEventType};
use crate::types::{
    ChannelId, NetConnectionId, can_send_with_margin, kAckDelayUs, kAckHistoryBits,
    kInitialCongestionWindow, kInitialRtoUs, kInitialRttVarUs, kInitialSrttUs,
    kMaxCongestionWindow, kMaxPacketBytes, kMaxRtoUs, kMinRtoUs, kPacketHeaderSize,
    kReceivedBacklogLimit, kReliableBacklogLimit,
};

#[derive(Clone, Debug)]
pub struct NetMessage {
    pub channel: ChannelId,
    pub sequence: u32,
    pub payload: Vec<u8>,
}

#[derive(Clone, Debug)]
pub struct NetConnectionStats {
    pub bytes_sent: u64,
    pub bytes_received: u64,
    pub packets_sent: u64,
    pub packets_received: u64,
    pub packets_rejected: u64,
    pub duplicate_packets: u64,
    pub messages_dropped: u64,
    pub reliable_messages_sent: u64,
    pub reliable_messages_received: u64,
    pub reliable_retransmits: u64,
    pub unreliable_messages_sent: u64,
    pub unreliable_messages_received: u64,
    pub rtt_samples: u64,
    pub rtt_ms: f64,
    pub rto_ms: f64,
    pub congestion_window: u32,
    pub reliable_backlog: u32,
    pub reliable_inflight: u32,
    pub suppressed_sends: u64,
    pub send_margin_probes: u64,
    pub send_margin_transitions: u32,
}

impl Default for NetConnectionStats {
    fn default() -> Self {
        Self {
            bytes_sent: 0,
            bytes_received: 0,
            packets_sent: 0,
            packets_received: 0,
            packets_rejected: 0,
            duplicate_packets: 0,
            messages_dropped: 0,
            reliable_messages_sent: 0,
            reliable_messages_received: 0,
            reliable_retransmits: 0,
            unreliable_messages_sent: 0,
            unreliable_messages_received: 0,
            rtt_samples: 0,
            rtt_ms: 0.0,
            rto_ms: 0.0,
            congestion_window: kInitialCongestionWindow,
            reliable_backlog: 0,
            reliable_inflight: 0,
            suppressed_sends: 0,
            send_margin_probes: 0,
            send_margin_transitions: 0,
        }
    }
}

struct OutReliable {
    payload: Vec<u8>,
    first_send_us: u64,
    last_send_us: u64,
    send_count: u32,
}

pub struct NetConnection {
    connection: NetConnectionId,
    connected: bool,
    closed: bool,
    next_reliable_sequence: u32,
    base_reliable_sequence: u32,
    next_unreliable_sequence: u32,
    last_unreliable_received: u32,
    next_reliable_contiguous: u32,
    receive_ack: u32,
    receive_ack_bits: u32,
    congestion_window: u32,
    srtt_us: u64,
    rtt_variance_us: u64,
    rto_us: u64,
    ack_pending: bool,
    ack_due_us: u64,
    out_reliable: BTreeMap<u32, OutReliable>,
    in_reliable: BTreeMap<u32, Vec<u8>>,
    received: VecDeque<NetMessage>,
    stats: NetConnectionStats,
    send_margin: u32,
    send_margin_enabled: bool,
    internal_ack_mode: bool,
    send_margin_reached: bool,
    next_probe_us: u64,
    send_margin_diagnostic: String,
}

fn sequence_newer(a: u32, b: u32) -> bool {
    (a.wrapping_sub(b) as i32) > 0
}

impl NetConnection {
    #[must_use]
    pub fn new(connection: NetConnectionId) -> Self {
        Self {
            connection,
            connected: connection != 0,
            closed: false,
            next_reliable_sequence: 1,
            base_reliable_sequence: 1,
            next_unreliable_sequence: 1,
            last_unreliable_received: 0,
            next_reliable_contiguous: 1,
            receive_ack: 0,
            receive_ack_bits: 0,
            congestion_window: kInitialCongestionWindow,
            srtt_us: kInitialSrttUs,
            rtt_variance_us: kInitialRttVarUs,
            rto_us: kInitialRtoUs,
            ack_pending: false,
            ack_due_us: 0,
            out_reliable: BTreeMap::new(),
            in_reliable: BTreeMap::new(),
            received: VecDeque::new(),
            stats: NetConnectionStats::default(),
            send_margin: 0,
            send_margin_enabled: true,
            internal_ack_mode: false,
            send_margin_reached: false,
            next_probe_us: 0,
            send_margin_diagnostic: String::new(),
        }
    }

    #[must_use]
    pub fn id(&self) -> NetConnectionId {
        self.connection
    }

    #[must_use]
    pub fn connected(&self) -> bool {
        self.connected
    }

    #[must_use]
    pub fn closed(&self) -> bool {
        self.closed
    }

    #[must_use]
    pub fn stats(&self) -> &NetConnectionStats {
        &self.stats
    }

    pub fn set_send_margin(&mut self, margin: u32) {
        if margin != 0 && !can_send_with_margin(crate::types::kSendMarginSequenceLength, margin) {
            self.send_margin = crate::types::kMaxSendMargin;
            self.send_margin_diagnostic = format!(
                "send margin {margin} clamped to {}",
                crate::types::kMaxSendMargin
            );
        } else {
            self.send_margin = margin;
            self.send_margin_diagnostic.clear();
        }
    }

    #[must_use]
    pub fn send_margin(&self) -> u32 {
        self.send_margin
    }

    pub fn set_send_margin_enabled(&mut self, enabled: bool) {
        self.send_margin_enabled = enabled;
    }

    pub fn set_internal_ack_mode(&mut self, enabled: bool) {
        self.internal_ack_mode = enabled;
    }

    fn send_margin_active(&self) -> bool {
        self.send_margin != 0 && self.send_margin_enabled && !self.internal_ack_mode
    }

    #[must_use]
    pub fn send_margin_holding(&self) -> bool {
        self.send_margin_active() && self.send_margin_reached
    }

    fn refresh_send_margin_state(&mut self, now_us: u64) {
        if !self.send_margin_active() {
            if self.send_margin_reached {
                self.send_margin_reached = false;
                self.stats.send_margin_transitions += 1;
            }
            return;
        }
        let span = self
            .next_reliable_sequence
            .wrapping_sub(self.base_reliable_sequence);
        let reached = u64::from(span) + 1 + u64::from(self.send_margin)
            >= crate::types::kSeqNumberHalf
            || u64::from(span)
                >= u64::from(crate::types::kSendMarginSequenceLength) + u64::from(self.send_margin);
        // Simplified gate matching the C++ intent: hold once the outstanding
        // span reaches length+margin; release below it. The wrap-safety
        // predicate itself is enforced at configuration time above.
        let reached = reached && span >= self.send_margin;
        if reached != self.send_margin_reached {
            self.send_margin_reached = reached;
            self.stats.send_margin_transitions += 1;
            if reached {
                self.next_probe_us = now_us + crate::types::kSendMarginProbeIntervalUs;
            }
        }
    }

    pub fn handle_event(
        &mut self,
        event: &TransportEvent,
        now_us: u64,
        transport: &mut dyn NetTransport,
    ) {
        match event.ty {
            TransportEventType::Connected => {
                self.connected = true;
            }
            TransportEventType::Disconnected => {
                self.connected = false;
                self.closed = true;
            }
            TransportEventType::Message => {
                self.handle_packet(&event.data, now_us, transport);
            }
        }
    }

    fn deliver_received(&mut self, message: NetMessage) {
        if self.received.len() >= kReceivedBacklogLimit as usize {
            self.received.pop_front();
            self.stats.messages_dropped += 1;
        }
        self.received.push_back(message);
    }

    fn handle_packet(&mut self, datagram: &[u8], now_us: u64, transport: &mut dyn NetTransport) {
        let _ = transport;
        if self.closed {
            return;
        }
        let (header, payload) = match decode_packet(datagram) {
            Ok(decoded) => decoded,
            Err(_) => {
                self.stats.packets_rejected += 1;
                return;
            }
        };
        let reliable_flag = has_packet_flag(header.flags, PACKET_FLAG_RELIABLE);
        let is_reliable = header.reliable_seq != 0;
        if reliable_flag != is_reliable || (header.channel == ChannelId::Reliable && !is_reliable) {
            self.stats.packets_rejected += 1;
            return;
        }
        self.stats.packets_received += 1;
        self.stats.bytes_received += datagram.len() as u64;
        self.process_ack(&header, now_us);

        let newer = sequence_newer(header.sequence, self.last_unreliable_received);
        if newer {
            self.last_unreliable_received = header.sequence;
        }
        if header.reliable_seq != 0 {
            self.process_reliable(header.reliable_seq, payload, now_us);
            return;
        }
        if header.channel != ChannelId::Unreliable
            || has_packet_flag(header.flags, PACKET_FLAG_ACK_ONLY)
        {
            return;
        }
        if !newer {
            self.stats.duplicate_packets += 1;
            return;
        }
        if payload.is_empty() {
            return;
        }
        self.deliver_received(NetMessage {
            channel: ChannelId::Unreliable,
            sequence: header.sequence,
            payload: payload.to_vec(),
        });
        self.stats.unreliable_messages_received += 1;
    }

    fn process_ack(&mut self, header: &PacketHeader, now_us: u64) {
        if header.ack == 0 && header.ack_bits == 0 {
            return;
        }
        let mut acknowledged = Vec::new();
        for sequence in self.out_reliable.keys() {
            let sequence = *sequence;
            if sequence == header.ack && header.ack != 0 {
                acknowledged.push(sequence);
            } else if sequence < header.ack {
                let distance = header.ack - sequence;
                if distance <= kAckHistoryBits && (header.ack_bits & (1u32 << (distance - 1))) != 0
                {
                    acknowledged.push(sequence);
                }
            }
        }
        for &sequence in &acknowledged {
            if let Some(message) = self.out_reliable.remove(&sequence) {
                if message.send_count == 1 && now_us >= message.first_send_us {
                    self.update_rtt(now_us - message.first_send_us);
                }
                self.congestion_window = (self.congestion_window + 1).min(kMaxCongestionWindow);
            }
        }
        if !self.out_reliable.is_empty() || !acknowledged.is_empty() {
            self.base_reliable_sequence = self
                .out_reliable
                .keys()
                .next()
                .copied()
                .unwrap_or(self.next_reliable_sequence);
        }
        self.refresh_send_margin_state(now_us);
    }

    fn process_reliable(&mut self, sequence: u32, payload: &[u8], now_us: u64) {
        if sequence < self.next_reliable_contiguous {
            self.stats.duplicate_packets += 1;
        } else if sequence == self.next_reliable_contiguous {
            self.deliver_reliable(sequence, payload);
            self.next_reliable_contiguous += 1;
            while let Some(buffered) = self.in_reliable.remove(&self.next_reliable_contiguous) {
                let seq = self.next_reliable_contiguous;
                self.next_reliable_contiguous += 1;
                self.deliver_reliable(seq, &buffered);
            }
        } else {
            self.in_reliable
                .entry(sequence)
                .or_insert_with(|| payload.to_vec());
        }
        self.refresh_receive_ack();
        self.ack_pending = true;
        self.ack_due_us = now_us + kAckDelayUs;
    }

    fn deliver_reliable(&mut self, sequence: u32, payload: &[u8]) {
        if payload.is_empty() {
            return;
        }
        self.deliver_received(NetMessage {
            channel: ChannelId::Reliable,
            sequence,
            payload: payload.to_vec(),
        });
        self.stats.reliable_messages_received += 1;
    }

    fn refresh_receive_ack(&mut self) {
        let highest = self.next_reliable_contiguous.saturating_sub(1);
        self.receive_ack = highest;
        self.receive_ack_bits = 0;
        // Every sequence below the contiguous prefix was delivered, so its
        // history bit is set (bit i covers ack-1-i).
        for bit in 0..kAckHistoryBits {
            if highest > bit + 1 {
                self.receive_ack_bits |= 1u32 << bit;
            }
        }
    }

    fn send_packet(
        &mut self,
        transport: &mut dyn NetTransport,
        channel: ChannelId,
        flags: u16,
        reliable_sequence: u32,
        payload: &[u8],
    ) -> bool {
        if payload.len() > kMaxPacketBytes - kPacketHeaderSize {
            return false;
        }
        let sequence = self.next_unreliable_sequence;
        self.next_unreliable_sequence = self.next_unreliable_sequence.wrapping_add(1);
        let header = PacketHeader {
            flags,
            sequence,
            ack: self.receive_ack,
            ack_bits: self.receive_ack_bits,
            reliable_seq: reliable_sequence,
            channel,
            ..PacketHeader::default()
        };
        let bytes = encode_packet(&header, payload);
        if bytes.len() > kMaxPacketBytes {
            return false;
        }
        if !transport.send(self.connection, channel, &bytes) {
            return false;
        }
        self.stats.packets_sent += 1;
        self.stats.bytes_sent += bytes.len() as u64;
        true
    }

    fn send_ack_packet(&mut self, transport: &mut dyn NetTransport, now_us: u64) {
        let _ = now_us;
        self.ack_pending = false;
        let _ = self.send_packet(
            transport,
            ChannelId::Unreliable,
            PACKET_FLAG_ACK_ONLY,
            0,
            &[],
        );
    }

    fn update_rtt(&mut self, sample_us: u64) {
        let error = sample_us as i64 - self.srtt_us as i64;
        self.srtt_us = (self.srtt_us as i64 + error / 8).max(1) as u64;
        self.rtt_variance_us = (self.rtt_variance_us as i64
            + (error.abs() - self.rtt_variance_us as i64) / 4)
            .max(1) as u64;
        self.rto_us = (self.srtt_us + 4 * self.rtt_variance_us).clamp(kMinRtoUs, kMaxRtoUs);
        self.stats.rtt_samples += 1;
        self.stats.rtt_ms = self.srtt_us as f64 / 1000.0;
        self.stats.rto_ms = self.rto_us as f64 / 1000.0;
    }

    pub fn send_reliable(
        &mut self,
        transport: &mut dyn NetTransport,
        payload: &[u8],
        now_us: u64,
    ) -> bool {
        if self.closed || payload.len() > kMaxPacketBytes - kPacketHeaderSize {
            return false;
        }
        if self.out_reliable.len() >= kReliableBacklogLimit as usize {
            return false;
        }
        if self.send_margin_holding() {
            self.stats.suppressed_sends += 1;
            return false;
        }
        let sequence = self.next_reliable_sequence;
        self.next_reliable_sequence = self.next_reliable_sequence.wrapping_add(1);
        if self.next_reliable_sequence == 0 {
            self.next_reliable_sequence = 1;
        }
        self.out_reliable.insert(
            sequence,
            OutReliable {
                payload: payload.to_vec(),
                first_send_us: 0,
                last_send_us: 0,
                send_count: 0,
            },
        );
        self.stats.reliable_messages_sent += 1;
        self.flush_reliable(transport, now_us);
        self.refresh_send_margin_state(now_us);
        self.stats.reliable_backlog = self.out_reliable.len() as u32;
        self.stats.reliable_inflight = self
            .next_reliable_sequence
            .wrapping_sub(self.base_reliable_sequence);
        true
    }

    pub fn send_unreliable(
        &mut self,
        transport: &mut dyn NetTransport,
        payload: &[u8],
        _now_us: u64,
    ) -> bool {
        if self.closed {
            return false;
        }
        if self.send_margin_holding() {
            self.stats.suppressed_sends += 1;
            return false;
        }
        if self.send_packet(transport, ChannelId::Unreliable, 0, 0, payload) {
            self.stats.unreliable_messages_sent += 1;
            true
        } else {
            false
        }
    }

    fn flush_reliable(&mut self, transport: &mut dyn NetTransport, now_us: u64) {
        if self.send_margin_holding() {
            return;
        }
        if self.out_reliable.is_empty() {
            self.base_reliable_sequence = self.next_reliable_sequence;
            return;
        }
        let window_end = self.base_reliable_sequence + self.congestion_window;
        let sequences: Vec<u32> = self.out_reliable.keys().copied().collect();
        for sequence in sequences {
            if sequence >= window_end && sequence != self.base_reliable_sequence {
                // Window is [base, base+cwnd): at least the base always sends.
                if sequence >= window_end {
                    break;
                }
            }
            let should_send = {
                let message = &self.out_reliable[&sequence];
                message.send_count == 0
                    || now_us.saturating_sub(message.last_send_us) >= self.rto_us
            };
            if should_send {
                let payload = self.out_reliable[&sequence].payload.clone();
                if self.send_packet(
                    transport,
                    ChannelId::Reliable,
                    PACKET_FLAG_RELIABLE,
                    sequence,
                    &payload,
                ) {
                    let message = self.out_reliable.get_mut(&sequence).expect("just read");
                    if message.send_count == 0 {
                        message.first_send_us = now_us;
                    } else {
                        self.stats.reliable_retransmits += 1;
                    }
                    message.last_send_us = now_us;
                    message.send_count += 1;
                }
            }
        }
    }

    pub fn poll(&mut self, transport: &mut dyn NetTransport, now_us: u64) {
        while let Some(event) = transport.receive() {
            if event.connection == self.connection || event.connection != 0 {
                self.handle_event(&event, now_us, transport);
            }
        }
        if self.ack_pending && now_us >= self.ack_due_us {
            self.send_ack_packet(transport, now_us);
        }
        if self.send_margin_holding() && now_us >= self.next_probe_us {
            self.send_ack_packet(transport, now_us);
            self.stats.send_margin_probes += 1;
            self.next_probe_us = now_us + crate::types::kSendMarginProbeIntervalUs;
        }
        self.flush_reliable(transport, now_us);
        self.refresh_send_margin_state(now_us);
        self.stats.congestion_window = self.congestion_window;
        self.stats.reliable_backlog = self.out_reliable.len() as u32;
        self.stats.reliable_inflight = self
            .next_reliable_sequence
            .wrapping_sub(self.base_reliable_sequence);
    }

    pub fn receive(&mut self) -> Option<NetMessage> {
        self.received.pop_front()
    }
}
