//! Handshake messages and the wire-type allowlist.
//! Ported from `NetHandshake.h/.cpp` (message codecs + role/phase gate;
//! the opt-in size-envelope guard diagnostics are not carried over).

use crate::bitstream::{BitReader, BitWriter};
use crate::types::NetMessageType;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HandshakeState {
    Idle = 0,
    Connecting = 1,
    Challenging = 2,
    Authenticating = 3,
    Loading = 4,
    Active = 5,
    Rejected = 6,
    TimedOut = 7,
    Closed = 8,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum HandshakeRejectReason {
    #[default]
    None = 0,
    VersionMismatch = 1,
    ServerFull = 2,
    BadToken = 3,
    Timeout = 4,
    ProtocolError = 5,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HandshakeWireRole {
    Client = 0,
    Server = 1,
}

/// Allowlist of handshake type bytes a peer may send in a given pre-Active
/// phase. Reject is legal in every non-Active phase for both roles.
#[must_use]
pub fn is_supported_handshake_type(
    type_byte: u8,
    role: HandshakeWireRole,
    phase: HandshakeState,
) -> bool {
    if phase != HandshakeState::Active && type_byte == NetMessageType::Reject as u8 {
        return true;
    }
    match role {
        HandshakeWireRole::Client => match phase {
            HandshakeState::Connecting => type_byte == NetMessageType::Challenge as u8,
            HandshakeState::Authenticating => type_byte == NetMessageType::Welcome as u8,
            _ => false,
        },
        HandshakeWireRole::Server => match phase {
            HandshakeState::Connecting => type_byte == NetMessageType::Hello as u8,
            HandshakeState::Challenging => type_byte == NetMessageType::Auth as u8,
            HandshakeState::Loading => type_byte == NetMessageType::Ready as u8,
            _ => false,
        },
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct HelloMessage {
    pub session_hash: u32,
    pub build_id: u32,
    pub nonce: u64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ChallengeMessage {
    pub nonce: u64,
    pub server_tick: u64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AuthMessage {
    pub token: u64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct WelcomeMessage {
    pub player_id: u32,
    pub server_tick: u64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ReadyMessage {
    pub content_hash: u32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RejectMessage {
    pub reason: HandshakeRejectReason,
    pub session_hash_low32: u32,
}

#[must_use]
pub fn mix_u64(mut value: u64) -> u64 {
    value = value.wrapping_add(0x9E37_79B9_7F4A_7C15);
    value = (value ^ (value >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    value ^ (value >> 31)
}

pub const kAuthSecret: u64 = 0x9E37_79B9_7F4A_7C15;

#[must_use]
pub fn make_auth_token(client_nonce: u64, server_nonce: u64) -> u64 {
    mix_u64(client_nonce ^ mix_u64(server_nonce ^ kAuthSecret))
}

fn begin(payload: &[u8], expected: NetMessageType) -> Option<BitReader<'_>> {
    let mut reader = BitReader::new(payload);
    if reader.read_u8()? != expected as u8 {
        return None;
    }
    Some(reader)
}

#[must_use]
pub fn encode_hello(message: &HelloMessage) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u8(NetMessageType::Hello as u8);
    writer.write_u32(message.session_hash);
    writer.write_u32(message.build_id);
    writer.write_u64(message.nonce);
    writer.take()
}

#[must_use]
pub fn decode_hello(payload: &[u8]) -> Option<HelloMessage> {
    let mut reader = begin(payload, NetMessageType::Hello)?;
    let message = HelloMessage {
        session_hash: reader.read_u32()?,
        build_id: reader.read_u32()?,
        nonce: reader.read_u64()?,
    };
    (reader.ok() && reader.at_end()).then_some(message)
}

#[must_use]
pub fn encode_challenge(message: &ChallengeMessage) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u8(NetMessageType::Challenge as u8);
    writer.write_u64(message.nonce);
    writer.write_u64(message.server_tick);
    writer.take()
}

#[must_use]
pub fn decode_challenge(payload: &[u8]) -> Option<ChallengeMessage> {
    let mut reader = begin(payload, NetMessageType::Challenge)?;
    let message = ChallengeMessage {
        nonce: reader.read_u64()?,
        server_tick: reader.read_u64()?,
    };
    (reader.ok() && reader.at_end()).then_some(message)
}

#[must_use]
pub fn encode_auth(message: &AuthMessage) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u8(NetMessageType::Auth as u8);
    writer.write_u64(message.token);
    writer.take()
}

#[must_use]
pub fn decode_auth(payload: &[u8]) -> Option<AuthMessage> {
    let mut reader = begin(payload, NetMessageType::Auth)?;
    let message = AuthMessage {
        token: reader.read_u64()?,
    };
    (reader.ok() && reader.at_end()).then_some(message)
}

#[must_use]
pub fn encode_welcome(message: &WelcomeMessage) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u8(NetMessageType::Welcome as u8);
    writer.write_u32(message.player_id);
    writer.write_u64(message.server_tick);
    writer.take()
}

#[must_use]
pub fn decode_welcome(payload: &[u8]) -> Option<WelcomeMessage> {
    let mut reader = begin(payload, NetMessageType::Welcome)?;
    let message = WelcomeMessage {
        player_id: reader.read_u32()?,
        server_tick: reader.read_u64()?,
    };
    (reader.ok() && reader.at_end()).then_some(message)
}

#[must_use]
pub fn encode_ready(message: &ReadyMessage) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u8(NetMessageType::Ready as u8);
    writer.write_u32(message.content_hash);
    writer.take()
}

#[must_use]
pub fn decode_ready(payload: &[u8]) -> Option<ReadyMessage> {
    let mut reader = begin(payload, NetMessageType::Ready)?;
    let message = ReadyMessage {
        content_hash: reader.read_u32()?,
    };
    (reader.ok() && reader.at_end()).then_some(message)
}

#[must_use]
pub fn encode_reject(message: &RejectMessage) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u8(NetMessageType::Reject as u8);
    writer.write_u8(message.reason as u8);
    writer.write_u32(message.session_hash_low32);
    writer.take()
}

pub fn decode_reject(payload: &[u8]) -> Option<RejectMessage> {
    let mut reader = begin(payload, NetMessageType::Reject)?;
    let reason_raw = reader.read_u8()?;
    let reason = match reason_raw {
        0 => HandshakeRejectReason::None,
        1 => HandshakeRejectReason::VersionMismatch,
        2 => HandshakeRejectReason::ServerFull,
        3 => HandshakeRejectReason::BadToken,
        4 => HandshakeRejectReason::Timeout,
        5 => HandshakeRejectReason::ProtocolError,
        _ => return None,
    };
    let message = RejectMessage {
        reason,
        session_hash_low32: reader.read_u32()?,
    };
    (reader.ok() && reader.at_end()).then_some(message)
}
