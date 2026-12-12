//! Fixed 30-byte packet header codec. Ported from `NetPacket.h` and
//! `net_packet.cpp`. `ack_bits` bit i covers reliable sequence `ack-1-i`.

use crate::bitstream::{BitReader, BitWriter};
use crate::types::{
    ChannelId, channel_valid, kMaxPacketBytes, kNetMagic, kNetProtocolHash, kNetProtocolVersion,
    kPacketHeaderSize,
};

pub const PACKET_FLAG_RELIABLE: u16 = 1 << 0;
pub const PACKET_FLAG_ACK_ONLY: u16 = 1 << 1;

#[must_use]
pub fn has_packet_flag(flags: u16, flag: u16) -> bool {
    flags & flag != 0
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PacketHeader {
    pub magic: u32,
    pub version: u16,
    pub flags: u16,
    pub protocol_hash: u32,
    pub sequence: u32,
    pub ack: u32,
    pub ack_bits: u32,
    pub reliable_seq: u32,
    pub channel: ChannelId,
}

impl Default for PacketHeader {
    fn default() -> Self {
        Self {
            magic: kNetMagic,
            version: kNetProtocolVersion,
            flags: 0,
            protocol_hash: kNetProtocolHash,
            sequence: 0,
            ack: 0,
            ack_bits: 0,
            reliable_seq: 0,
            channel: ChannelId::Unreliable,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PacketDecodeError {
    None,
    TooShort,
    BadMagic,
    BadVersion,
    BadProtocolHash,
    BadChannel,
    BadReserved,
}

#[must_use]
pub fn encode_packet(header: &PacketHeader, payload: &[u8]) -> Vec<u8> {
    debug_assert!(kPacketHeaderSize + payload.len() <= kMaxPacketBytes);
    let mut writer = BitWriter::new();
    writer.write_u32(header.magic);
    writer.write_u16(header.version);
    writer.write_u16(header.flags);
    writer.write_u32(header.protocol_hash);
    writer.write_u32(header.sequence);
    writer.write_u32(header.ack);
    writer.write_u32(header.ack_bits);
    writer.write_u32(header.reliable_seq);
    writer.write_u8(header.channel as u8);
    writer.write_u8(0);
    writer.write_bytes(payload);
    writer.take()
}

pub fn decode_packet(datagram: &[u8]) -> Result<(PacketHeader, &[u8]), PacketDecodeError> {
    if datagram.len() < kPacketHeaderSize {
        return Err(PacketDecodeError::TooShort);
    }
    let mut reader = BitReader::new(datagram);
    let magic = reader.read_u32().ok_or(PacketDecodeError::TooShort)?;
    let version = reader.read_u16().ok_or(PacketDecodeError::TooShort)?;
    let flags = reader.read_u16().ok_or(PacketDecodeError::TooShort)?;
    let protocol_hash = reader.read_u32().ok_or(PacketDecodeError::TooShort)?;
    let sequence = reader.read_u32().ok_or(PacketDecodeError::TooShort)?;
    let ack = reader.read_u32().ok_or(PacketDecodeError::TooShort)?;
    let ack_bits = reader.read_u32().ok_or(PacketDecodeError::TooShort)?;
    let reliable_seq = reader.read_u32().ok_or(PacketDecodeError::TooShort)?;
    let channel_raw = reader.read_u8().ok_or(PacketDecodeError::TooShort)?;
    let reserved = reader.read_u8().ok_or(PacketDecodeError::TooShort)?;

    if magic != kNetMagic {
        return Err(PacketDecodeError::BadMagic);
    }
    if version != kNetProtocolVersion {
        return Err(PacketDecodeError::BadVersion);
    }
    if protocol_hash != kNetProtocolHash {
        return Err(PacketDecodeError::BadProtocolHash);
    }
    if !channel_valid(channel_raw) {
        return Err(PacketDecodeError::BadChannel);
    }
    if reserved != 0 {
        return Err(PacketDecodeError::BadReserved);
    }
    let channel = if channel_raw == 0 {
        ChannelId::Reliable
    } else {
        ChannelId::Unreliable
    };
    let payload = &datagram[reader.offset()..];
    Ok((
        PacketHeader {
            magic,
            version,
            flags,
            protocol_hash,
            sequence,
            ack,
            ack_bits,
            reliable_seq,
            channel,
        },
        payload,
    ))
}
