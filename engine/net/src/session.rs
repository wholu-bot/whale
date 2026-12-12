//! Client/server session facades over the handshake state machines.
//! Ported from `NetClient.h/.cpp` and `NetServer.h/.cpp` (core flows; the
//! opt-in handshake wire/size guard diagnostics are not carried over).

use std::collections::{HashMap, VecDeque};

use crate::connection::{NetConnection, NetMessage};
use crate::handshake::{
    AuthMessage, ChallengeMessage, HandshakeRejectReason, HandshakeState, HelloMessage,
    ReadyMessage, RejectMessage, WelcomeMessage, decode_auth, decode_challenge, decode_hello,
    decode_ready, decode_reject, decode_welcome, encode_auth, encode_challenge, encode_hello,
    encode_ready, encode_reject, encode_welcome, make_auth_token, mix_u64,
};
use crate::transport::{NetTransport, TransportEvent, TransportEventType};
use crate::types::{
    NetConnectionId, NetMessageType, TransportAddress, kHandshakeTimeoutUs, kInvalidConnection,
    kReceivedBacklogLimit,
};

#[derive(Clone, Copy, Debug)]
pub struct NetClientConfig {
    pub session_hash: u32,
    pub build_id: u32,
    pub content_hash: u32,
    pub nonce_seed: u64,
    pub handshake_timeout_us: u64,
}

impl Default for NetClientConfig {
    fn default() -> Self {
        Self {
            session_hash: 0,
            build_id: 0,
            content_hash: 0,
            nonce_seed: 1,
            handshake_timeout_us: kHandshakeTimeoutUs,
        }
    }
}

pub struct NetClient {
    transport: Box<dyn NetTransport>,
    config: NetClientConfig,
    connection: Option<NetConnection>,
    connection_id: NetConnectionId,
    state: HandshakeState,
    rejection: HandshakeRejectReason,
    rejection_hash: u32,
    player_id: u32,
    client_nonce: u64,
    server_nonce: u64,
    connect_time_us: u64,
    pending: VecDeque<NetMessage>,
}

impl NetClient {
    #[must_use]
    pub fn new(transport: Box<dyn NetTransport>, config: NetClientConfig) -> Self {
        Self {
            transport,
            config,
            connection: None,
            connection_id: kInvalidConnection,
            state: HandshakeState::Idle,
            rejection: HandshakeRejectReason::None,
            rejection_hash: 0,
            player_id: 0,
            client_nonce: 0,
            server_nonce: 0,
            connect_time_us: 0,
            pending: VecDeque::new(),
        }
    }

    pub fn connect(&mut self, remote: TransportAddress, now_us: u64) -> bool {
        if self.state == HandshakeState::Active {
            return false;
        }
        if self.connection_id != kInvalidConnection {
            self.transport.disconnect(self.connection_id);
        }
        self.connection = None;
        self.connection_id = kInvalidConnection;
        self.connection_id = self.transport.connect(remote);
        if self.connection_id == kInvalidConnection {
            self.state = HandshakeState::Closed;
            return false;
        }
        self.connection = Some(NetConnection::new(self.connection_id));
        self.client_nonce = mix_u64(self.config.nonce_seed ^ u64::from(self.connection_id));
        self.connect_time_us = now_us;
        self.state = HandshakeState::Connecting;
        let hello = HelloMessage {
            session_hash: self.config.session_hash,
            build_id: self.config.build_id,
            nonce: self.client_nonce,
        };
        if let Some(connection) = &mut self.connection {
            let _ = connection.send_reliable(&mut *self.transport, &encode_hello(&hello), now_us);
        }
        true
    }

    pub fn disconnect(&mut self, _now_us: u64) {
        if self.connection_id != kInvalidConnection {
            self.transport.disconnect(self.connection_id);
        }
        self.state = HandshakeState::Closed;
    }

    pub fn poll(&mut self, now_us: u64) {
        self.transport.poll(now_us);
        if self.connection.is_some() {
            let connection_id = self.connection_id;
            while let Some(event) = self.transport.receive() {
                if event.connection != connection_id {
                    continue;
                }
                let disconnected = event.ty == TransportEventType::Disconnected;
                if let Some(connection) = &mut self.connection {
                    connection.handle_event(&event, now_us, &mut *self.transport);
                }
                if disconnected
                    && !matches!(
                        self.state,
                        HandshakeState::Rejected | HandshakeState::TimedOut
                    )
                {
                    self.state = HandshakeState::Closed;
                }
            }
            if let Some(connection) = &mut self.connection {
                connection.poll(&mut *self.transport, now_us);
            }
            loop {
                let message = self
                    .connection
                    .as_mut()
                    .and_then(|connection| connection.receive());
                match message {
                    Some(message) => self.process_message(message, now_us),
                    None => break,
                }
            }
        }
        if !matches!(
            self.state,
            HandshakeState::Active
                | HandshakeState::Rejected
                | HandshakeState::TimedOut
                | HandshakeState::Closed
        ) && now_us
            >= self
                .connect_time_us
                .saturating_add(self.config.handshake_timeout_us)
        {
            self.state = HandshakeState::TimedOut;
        }
    }

    fn process_message(&mut self, message: NetMessage, now_us: u64) {
        if message.payload.is_empty() {
            return;
        }
        if self.state == HandshakeState::Active {
            self.pending.push_back(message);
            return;
        }
        match message.payload[0] {
            x if x == NetMessageType::Challenge as u8 => {
                if self.state != HandshakeState::Connecting {
                    self.rejection = HandshakeRejectReason::ProtocolError;
                    self.state = HandshakeState::Rejected;
                    return;
                }
                let Some(challenge) = decode_challenge(&message.payload) else {
                    self.rejection = HandshakeRejectReason::ProtocolError;
                    self.state = HandshakeState::Rejected;
                    return;
                };
                self.server_nonce = challenge.nonce;
                let auth = AuthMessage {
                    token: make_auth_token(self.client_nonce, self.server_nonce),
                };
                if let Some(connection) = &mut self.connection {
                    let _ =
                        connection.send_reliable(&mut *self.transport, &encode_auth(&auth), now_us);
                }
                self.state = HandshakeState::Authenticating;
            }
            x if x == NetMessageType::Welcome as u8 => {
                if self.state != HandshakeState::Authenticating {
                    self.rejection = HandshakeRejectReason::ProtocolError;
                    self.state = HandshakeState::Rejected;
                    return;
                }
                let Some(welcome) = decode_welcome(&message.payload) else {
                    self.rejection = HandshakeRejectReason::ProtocolError;
                    self.state = HandshakeState::Rejected;
                    return;
                };
                self.player_id = welcome.player_id;
                let ready = ReadyMessage {
                    content_hash: self.config.content_hash,
                };
                if let Some(connection) = &mut self.connection {
                    let _ = connection.send_reliable(
                        &mut *self.transport,
                        &encode_ready(&ready),
                        now_us,
                    );
                }
                self.state = HandshakeState::Active;
            }
            x if x == NetMessageType::Reject as u8 => {
                let Some(reject) = decode_reject(&message.payload) else {
                    self.rejection = HandshakeRejectReason::ProtocolError;
                    self.state = HandshakeState::Rejected;
                    return;
                };
                self.rejection = reject.reason;
                self.rejection_hash = reject.session_hash_low32;
                self.state = HandshakeState::Rejected;
                if self.connection_id != kInvalidConnection {
                    self.transport.disconnect(self.connection_id);
                }
            }
            _ => {}
        }
    }

    #[must_use]
    pub fn state(&self) -> HandshakeState {
        self.state
    }

    #[must_use]
    pub fn rejection(&self) -> HandshakeRejectReason {
        self.rejection
    }

    #[must_use]
    pub fn rejection_hash(&self) -> u32 {
        self.rejection_hash
    }

    #[must_use]
    pub fn player_id(&self) -> u32 {
        self.player_id
    }

    #[must_use]
    pub fn connection_id(&self) -> NetConnectionId {
        self.connection_id
    }

    pub fn send_reliable(&mut self, payload: &[u8], now_us: u64) -> bool {
        match &mut self.connection {
            Some(connection) => connection.send_reliable(&mut *self.transport, payload, now_us),
            None => false,
        }
    }

    pub fn send_unreliable(&mut self, payload: &[u8], now_us: u64) -> bool {
        match &mut self.connection {
            Some(connection) => connection.send_unreliable(&mut *self.transport, payload, now_us),
            None => false,
        }
    }

    pub fn receive(&mut self) -> Option<NetMessage> {
        self.pending.pop_front()
    }

    pub fn transport(&mut self) -> &mut dyn NetTransport {
        &mut *self.transport
    }
}

// ---- server ---------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
pub struct NetServerConfig {
    pub port: u16,
    pub session_hash: u32,
    pub max_clients: u32,
    pub handshake_timeout_us: u64,
    pub idle_timeout_us: u64,
    pub nonce_seed: u64,
}

impl Default for NetServerConfig {
    fn default() -> Self {
        Self {
            port: 0,
            session_hash: 0,
            max_clients: 8,
            handshake_timeout_us: kHandshakeTimeoutUs,
            idle_timeout_us: 30_000_000,
            nonce_seed: 1,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct NetServerPeer {
    pub connection: NetConnectionId,
    pub state: HandshakeState,
    pub player_id: u32,
    pub connected_at_us: u64,
    pub rejection: HandshakeRejectReason,
}

struct Peer {
    connection: NetConnectionId,
    channel: NetConnection,
    state: HandshakeState,
    player_id: u32,
    connected_at_us: u64,
    last_activity_us: u64,
    client_nonce: u64,
    server_nonce: u64,
    rejection: HandshakeRejectReason,
    pending: VecDeque<NetMessage>,
}

pub struct NetServer {
    transport: Box<dyn NetTransport>,
    config: NetServerConfig,
    peers: HashMap<NetConnectionId, Peer>,
    next_player_id: u32,
    started: bool,
}

impl NetServer {
    #[must_use]
    pub fn new(transport: Box<dyn NetTransport>, config: NetServerConfig) -> Self {
        Self {
            transport,
            config,
            peers: HashMap::new(),
            next_player_id: 1,
            started: false,
        }
    }

    pub fn start(&mut self) -> bool {
        self.started = self.transport.listen(self.config.port);
        self.started
    }

    pub fn stop(&mut self, now_us: u64) {
        let _ = now_us;
        let ids: Vec<NetConnectionId> = self.peers.keys().copied().collect();
        for id in ids {
            self.transport.disconnect(id);
        }
        self.peers.clear();
        self.started = false;
    }

    pub fn poll(&mut self, now_us: u64) {
        self.transport.poll(now_us);
        while let Some(event) = self.transport.receive() {
            self.handle_event(event, now_us);
        }
        // Drain reliable deliveries and run timers per peer. The peer is
        // taken out of the map while it is polled/processed so its channel
        // can borrow the transport without a self-borrow conflict.
        let ids: Vec<NetConnectionId> = self.peers.keys().copied().collect();
        for id in ids {
            let Some(mut peer) = self.peers.remove(&id) else {
                continue;
            };
            let mut messages = Vec::new();
            while let Some(message) = peer.channel.receive() {
                messages.push(message);
            }
            peer.channel.poll(&mut *self.transport, now_us);
            let timed_out = !matches!(
                peer.state,
                HandshakeState::Active
                    | HandshakeState::Rejected
                    | HandshakeState::TimedOut
                    | HandshakeState::Closed
            ) && now_us
                >= peer
                    .connected_at_us
                    .saturating_add(self.config.handshake_timeout_us);
            let idle_out = peer.state == HandshakeState::Active
                && self.config.idle_timeout_us != 0
                && now_us.saturating_sub(peer.last_activity_us) > self.config.idle_timeout_us;
            if timed_out {
                peer.state = HandshakeState::TimedOut;
                self.send_reject_for(&mut peer, HandshakeRejectReason::Timeout, now_us);
            } else if idle_out {
                peer.state = HandshakeState::Closed;
            }
            for message in messages {
                self.process_message(&mut peer, message, now_us);
            }
            if peer.state != HandshakeState::Closed {
                self.peers.insert(id, peer);
            }
        }
    }

    fn handle_event(&mut self, event: TransportEvent, now_us: u64) {
        match event.ty {
            TransportEventType::Connected => {
                if self.peers.contains_key(&event.connection) {
                    return;
                }
                let peer = Peer {
                    connection: event.connection,
                    channel: NetConnection::new(event.connection),
                    state: HandshakeState::Connecting,
                    player_id: 0,
                    connected_at_us: now_us,
                    last_activity_us: now_us,
                    client_nonce: 0,
                    server_nonce: 0,
                    rejection: HandshakeRejectReason::None,
                    pending: VecDeque::new(),
                };
                self.peers.insert(event.connection, peer);
                if (self.peers.len() as u32) > self.config.max_clients {
                    let mut peer = self.peers.remove(&event.connection).expect("peer exists");
                    self.send_reject_for(&mut peer, HandshakeRejectReason::ServerFull, now_us);
                    peer.state = HandshakeState::Rejected;
                    self.peers.insert(event.connection, peer);
                }
            }
            TransportEventType::Disconnected => {
                self.peers.remove(&event.connection);
            }
            TransportEventType::Message => {
                if let Some(peer) = self.peers.get_mut(&event.connection) {
                    peer.last_activity_us = now_us;
                    peer.channel
                        .handle_event(&event, now_us, &mut *self.transport);
                }
            }
        }
    }

    fn send_reject_for(&mut self, peer: &mut Peer, reason: HandshakeRejectReason, now_us: u64) {
        peer.rejection = reason;
        let message = RejectMessage {
            reason,
            session_hash_low32: self.config.session_hash,
        };
        let _ = peer
            .channel
            .send_reliable(&mut *self.transport, &encode_reject(&message), now_us);
    }

    fn process_message(&mut self, peer: &mut Peer, message: NetMessage, now_us: u64) {
        if message.payload.is_empty() {
            return;
        }
        if peer.state == HandshakeState::Active {
            if peer.pending.len() >= kReceivedBacklogLimit as usize {
                peer.pending.pop_front();
            }
            peer.pending.push_back(message);
            return;
        }
        if matches!(
            peer.state,
            HandshakeState::Rejected | HandshakeState::TimedOut | HandshakeState::Closed
        ) {
            return;
        }
        match message.payload[0] {
            x if x == NetMessageType::Hello as u8 => {
                if !matches!(
                    peer.state,
                    HandshakeState::Connecting | HandshakeState::Challenging
                ) {
                    self.send_reject_for(peer, HandshakeRejectReason::ProtocolError, now_us);
                    peer.state = HandshakeState::Rejected;
                    return;
                }
                let Some(hello) = decode_hello(&message.payload) else {
                    self.send_reject_for(peer, HandshakeRejectReason::ProtocolError, now_us);
                    peer.state = HandshakeState::Rejected;
                    return;
                };
                if hello.session_hash != self.config.session_hash {
                    self.send_reject_for(peer, HandshakeRejectReason::VersionMismatch, now_us);
                    peer.state = HandshakeState::Rejected;
                    return;
                }
                peer.client_nonce = hello.nonce;
                peer.server_nonce = mix_u64(
                    self.config.nonce_seed
                        ^ (u64::from(peer.connection) << 16)
                        ^ peer.connected_at_us,
                );
                let challenge = ChallengeMessage {
                    nonce: peer.server_nonce,
                    server_tick: now_us / 16_666,
                };
                let _ = peer.channel.send_reliable(
                    &mut *self.transport,
                    &encode_challenge(&challenge),
                    now_us,
                );
                peer.state = HandshakeState::Challenging;
            }
            x if x == NetMessageType::Auth as u8 => {
                if peer.state != HandshakeState::Challenging {
                    self.send_reject_for(peer, HandshakeRejectReason::ProtocolError, now_us);
                    peer.state = HandshakeState::Rejected;
                    return;
                }
                let Some(auth) = decode_auth(&message.payload) else {
                    self.send_reject_for(peer, HandshakeRejectReason::ProtocolError, now_us);
                    peer.state = HandshakeState::Rejected;
                    return;
                };
                if auth.token != make_auth_token(peer.client_nonce, peer.server_nonce) {
                    self.send_reject_for(peer, HandshakeRejectReason::BadToken, now_us);
                    peer.state = HandshakeState::Rejected;
                    return;
                }
                if peer.player_id == 0 {
                    peer.player_id = self.next_player_id;
                    self.next_player_id += 1;
                }
                let welcome = WelcomeMessage {
                    player_id: peer.player_id,
                    server_tick: now_us / 16_666,
                };
                let _ = peer.channel.send_reliable(
                    &mut *self.transport,
                    &encode_welcome(&welcome),
                    now_us,
                );
                peer.state = HandshakeState::Loading;
            }
            x if x == NetMessageType::Ready as u8 => {
                if peer.state != HandshakeState::Loading {
                    self.send_reject_for(peer, HandshakeRejectReason::ProtocolError, now_us);
                    peer.state = HandshakeState::Rejected;
                    return;
                }
                if decode_ready(&message.payload).is_none() {
                    self.send_reject_for(peer, HandshakeRejectReason::ProtocolError, now_us);
                    peer.state = HandshakeState::Rejected;
                    return;
                }
                peer.state = HandshakeState::Active;
            }
            _ => {}
        }
    }

    #[must_use]
    pub fn peer(&self, connection: NetConnectionId) -> Option<NetServerPeer> {
        self.peers.get(&connection).map(|peer| NetServerPeer {
            connection: peer.connection,
            state: peer.state,
            player_id: peer.player_id,
            connected_at_us: peer.connected_at_us,
            rejection: peer.rejection,
        })
    }

    #[must_use]
    pub fn peers(&self) -> Vec<NetServerPeer> {
        let mut out: Vec<NetServerPeer> = self
            .peers
            .values()
            .map(|peer| NetServerPeer {
                connection: peer.connection,
                state: peer.state,
                player_id: peer.player_id,
                connected_at_us: peer.connected_at_us,
                rejection: peer.rejection,
            })
            .collect();
        out.sort_by_key(|peer| peer.connection);
        out
    }

    #[must_use]
    pub fn active_peers(&self) -> Vec<NetConnectionId> {
        let mut out: Vec<NetConnectionId> = self
            .peers
            .values()
            .filter(|peer| peer.state == HandshakeState::Active)
            .map(|peer| peer.connection)
            .collect();
        out.sort_unstable();
        out
    }

    pub fn send_reliable(
        &mut self,
        connection: NetConnectionId,
        payload: &[u8],
        now_us: u64,
    ) -> bool {
        match self.peers.get_mut(&connection) {
            Some(peer) => peer
                .channel
                .send_reliable(&mut *self.transport, payload, now_us),
            None => false,
        }
    }

    pub fn send_unreliable(
        &mut self,
        connection: NetConnectionId,
        payload: &[u8],
        now_us: u64,
    ) -> bool {
        match self.peers.get_mut(&connection) {
            Some(peer) => peer
                .channel
                .send_unreliable(&mut *self.transport, payload, now_us),
            None => false,
        }
    }

    pub fn receive(&mut self) -> Option<(NetConnectionId, NetMessage)> {
        let ids: Vec<NetConnectionId> = self.peers.keys().copied().collect();
        for id in ids {
            if let Some(peer) = self.peers.get_mut(&id) {
                if let Some(message) = peer.pending.pop_front() {
                    return Some((id, message));
                }
            }
        }
        None
    }

    pub fn transport(&mut self) -> &mut dyn NetTransport {
        &mut *self.transport
    }
}
