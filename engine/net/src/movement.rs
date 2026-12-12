//! Prediction wire format: quantized move commands, bundles and acks.
//! Ported from `NetMovement.h/.cpp`. Inputs are quantized before they are
//! simulated so client and server run identical values.

use crate::bitstream::{BitReader, BitWriter};
use crate::types::{CharacterState, GroundState, Quat, Vec3};

pub const kMoveCommandBytes: usize = 13;
pub const kMaxBundledMoves: usize = 16;
pub const kMaxMoveBundleBytes: usize = 1 + kMaxBundledMoves * kMoveCommandBytes;
pub const kMovePositionQuantum: f32 = 1.0 / 1024.0;
pub const kMoveVelocityQuantum: f32 = 1.0 / 64.0;
pub const kMoveNormalQuantum: f32 = 1.0 / 16384.0;
pub const kMoveRotationQuantum: f32 = 1.0 / 32767.0;
pub const kMoveDirectionScale: f32 = 127.0;
pub const kYawUnitsPerTurn: f32 = 65536.0;

pub const MOVE_BUTTON_JUMP: u16 = 1 << 0;
pub const MOVE_BUTTON_SPRINT: u16 = 1 << 1;
pub const MOVE_BUTTON_FIRE: u16 = 1 << 2;
pub const MOVE_BUTTON_CROUCH: u16 = 1 << 3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MoveRejectReason {
    None,
    NonFiniteInput,
    BadSequence,
    BadDtTicks,
    MagnitudeTooLarge,
    UnknownPlayer,
    QueueFull,
    RateLimited,
    JumpNotGrounded,
    MalformedBundle,
}

impl MoveRejectReason {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::NonFiniteInput => "non_finite_input",
            Self::BadSequence => "bad_sequence",
            Self::BadDtTicks => "bad_dt_ticks",
            Self::MagnitudeTooLarge => "magnitude_too_large",
            Self::UnknownPlayer => "unknown_player",
            Self::QueueFull => "queue_full",
            Self::RateLimited => "rate_limited",
            Self::JumpNotGrounded => "jump_not_grounded",
            Self::MalformedBundle => "malformed_bundle",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct MoveInput {
    pub move_: Vec3,
    pub yaw_deg: f32,
    pub pitch_deg: f32,
    pub buttons: u16,
    pub dt_ticks: u8,
}

impl Default for MoveInput {
    fn default() -> Self {
        Self {
            move_: Vec3::default(),
            yaw_deg: 0.0,
            pitch_deg: 0.0,
            buttons: 0,
            dt_ticks: 1,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MoveCommand {
    pub seq: u32,
    pub move_x: i8,
    pub move_z: i8,
    pub yaw: u16,
    pub pitch: i16,
    pub buttons: u16,
    pub dt_ticks: u8,
    pub action_id: u64,
    pub replay_unconfirmed: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct MoveConfig {
    pub max_speed: f32,
    pub fixed_dt: f32,
    pub max_dt_ticks: u8,
}

impl Default for MoveConfig {
    fn default() -> Self {
        Self {
            max_speed: 6.0,
            fixed_dt: 1.0 / 60.0,
            max_dt_ticks: 4,
        }
    }
}

fn quantize_scaled(value: f32, inverse_quantum: f32, low: i32, high: i32) -> i32 {
    let scaled = value * inverse_quantum;
    if !scaled.is_finite() {
        return 0;
    }
    let rounded = scaled.round();
    if rounded <= low as f32 {
        low
    } else if rounded >= high as f32 {
        high
    } else {
        rounded as i32
    }
}

fn quantize_i16(value: f32, inverse_quantum: f32) -> i16 {
    quantize_scaled(value, inverse_quantum, -32767, 32767) as i16
}

fn wrap_yaw(yaw_deg: f32) -> u16 {
    if !yaw_deg.is_finite() {
        return 0;
    }
    let mut turns = (yaw_deg / 360.0).fract();
    if turns < 0.0 {
        turns += 1.0;
    }
    (turns * kYawUnitsPerTurn).round() as u32 as u16
}

fn quantize_pitch(pitch_deg: f32) -> i16 {
    if !pitch_deg.is_finite() {
        return 0;
    }
    (pitch_deg.clamp(-90.0, 90.0) * 100.0).round() as i16
}

#[must_use]
pub fn make_move_command(seq: u32, input: &MoveInput, config: &MoveConfig) -> Option<MoveCommand> {
    if seq == 0
        || !input.move_.x.is_finite()
        || !input.move_.y.is_finite()
        || !input.move_.z.is_finite()
        || !input.yaw_deg.is_finite()
        || !input.pitch_deg.is_finite()
        || input.dt_ticks == 0
        || input.dt_ticks > config.max_dt_ticks
    {
        return None;
    }
    let (mut x, mut z) = (input.move_.x, input.move_.z);
    let magnitude_squared = x * x + z * z;
    if magnitude_squared > 1.0 {
        let inverse = 1.0 / magnitude_squared.sqrt();
        x *= inverse;
        z *= inverse;
    }
    Some(MoveCommand {
        seq,
        move_x: quantize_scaled(x, kMoveDirectionScale, -127, 127) as i8,
        move_z: quantize_scaled(z, kMoveDirectionScale, -127, 127) as i8,
        yaw: wrap_yaw(input.yaw_deg),
        pitch: quantize_pitch(input.pitch_deg),
        buttons: input.buttons,
        dt_ticks: input.dt_ticks,
        action_id: 0,
        replay_unconfirmed: false,
    })
}

#[must_use]
pub fn validate_move_command(
    command: &MoveCommand,
    config: &MoveConfig,
    on_ground: bool,
) -> MoveRejectReason {
    if command.seq == 0 {
        return MoveRejectReason::BadSequence;
    }
    if command.dt_ticks == 0 || command.dt_ticks > config.max_dt_ticks {
        return MoveRejectReason::BadDtTicks;
    }
    let x = f32::from(command.move_x) / kMoveDirectionScale;
    let z = f32::from(command.move_z) / kMoveDirectionScale;
    if x * x + z * z > 1.05 {
        return MoveRejectReason::MagnitudeTooLarge;
    }
    if command.buttons & MOVE_BUTTON_JUMP != 0 && !on_ground {
        return MoveRejectReason::JumpNotGrounded;
    }
    MoveRejectReason::None
}

#[must_use]
pub fn move_direction(command: &MoveCommand) -> Vec3 {
    Vec3 {
        x: f32::from(command.move_x) / kMoveDirectionScale,
        y: 0.0,
        z: f32::from(command.move_z) / kMoveDirectionScale,
    }
}

#[must_use]
pub fn command_yaw_deg(command: &MoveCommand) -> f32 {
    f32::from(command.yaw) * (360.0 / kYawUnitsPerTurn)
}

#[must_use]
pub fn command_pitch_deg(command: &MoveCommand) -> f32 {
    f32::from(command.pitch) * 0.01
}

#[must_use]
pub fn command_rotation(command: &MoveCommand) -> Quat {
    let half = command_yaw_deg(command).to_radians() * 0.5;
    Quat {
        x: 0.0,
        y: half.sin(),
        z: 0.0,
        w: half.cos(),
    }
}

#[must_use]
pub fn shortest_angle_deg(a: f32, b: f32) -> f32 {
    let mut delta = (a - b) % 360.0;
    if delta > 180.0 {
        delta -= 360.0;
    } else if delta < -180.0 {
        delta += 360.0;
    }
    delta
}

fn write_command(writer: &mut BitWriter, command: &MoveCommand) {
    writer.write_u32(command.seq);
    writer.write_u8(command.move_x as u8);
    writer.write_u8(command.move_z as u8);
    writer.write_u16(command.yaw);
    writer.write_i16(command.pitch);
    writer.write_u16(command.buttons);
    writer.write_u8(command.dt_ticks);
}

fn read_command(reader: &mut BitReader) -> Option<MoveCommand> {
    let seq = reader.read_u32()?;
    let move_x = reader.read_u8()? as i8;
    let move_z = reader.read_u8()? as i8;
    let yaw = reader.read_u16()?;
    let pitch = reader.read_i16()?;
    let buttons = reader.read_u16()?;
    let dt_ticks = reader.read_u8()?;
    Some(MoveCommand {
        seq,
        move_x,
        move_z,
        yaw,
        pitch,
        buttons,
        dt_ticks,
        action_id: 0,
        replay_unconfirmed: false,
    })
}

#[must_use]
pub fn encode_move_command(command: &MoveCommand) -> Vec<u8> {
    let mut writer = BitWriter::new();
    write_command(&mut writer, command);
    writer.take()
}

#[must_use]
pub fn decode_move_command(payload: &[u8]) -> Option<MoveCommand> {
    let mut reader = BitReader::new(payload);
    let command = read_command(&mut reader)?;
    (reader.ok() && reader.at_end()).then_some(command)
}

#[must_use]
pub fn encode_move_bundle(commands: &[MoveCommand]) -> Vec<u8> {
    let mut writer = BitWriter::new();
    let count = commands.len().min(kMaxBundledMoves);
    writer.write_u8(count as u8);
    for command in commands.iter().take(count) {
        write_command(&mut writer, command);
    }
    writer.take()
}

#[must_use]
pub fn decode_move_bundle(payload: &[u8]) -> Option<Vec<MoveCommand>> {
    let mut reader = BitReader::new(payload);
    let count = reader.read_u8()?;
    if count == 0 || count as usize > kMaxBundledMoves {
        return None;
    }
    let mut commands = Vec::with_capacity(count as usize);
    let mut previous_seq = 0u32;
    for _ in 0..count {
        let command = read_command(&mut reader)?;
        if command.seq == 0 || command.seq <= previous_seq {
            return None;
        }
        previous_seq = command.seq;
        commands.push(command);
    }
    (reader.ok() && reader.at_end()).then_some(commands)
}

// ---- quantized character state in acks ---------------------------------------

fn pack_ground(state: &CharacterState) -> u8 {
    let mut flags = 0u8;
    if state.ground == GroundState::OnGround {
        flags |= 1;
    }
    if state.ground == GroundState::OnSteepGround {
        flags |= 2;
    }
    if state.ground == GroundState::InAir {
        flags |= 4;
    }
    if state.supported {
        flags |= 8;
    }
    if state.on_ground {
        flags |= 16;
    }
    if state.on_steep_ground {
        flags |= 32;
    }
    flags
}

fn unpack_ground(flags: u8) -> GroundState {
    if flags & 2 != 0 {
        GroundState::OnSteepGround
    } else if flags & 4 != 0 {
        GroundState::InAir
    } else if flags & 1 != 0 {
        GroundState::OnGround
    } else {
        GroundState::NotSupported
    }
}

pub fn write_character_state(writer: &mut BitWriter, state: &CharacterState) {
    for value in [state.position.x, state.position.y, state.position.z] {
        writer.write_i32(quantize_scaled(
            value,
            1.0 / kMovePositionQuantum,
            -2_147_483_647,
            2_147_483_647,
        ));
    }
    for value in [
        state.rotation.x,
        state.rotation.y,
        state.rotation.z,
        state.rotation.w,
    ] {
        writer.write_i16(quantize_i16(value, 1.0 / kMoveRotationQuantum));
    }
    for value in [
        state.linear_velocity.x,
        state.linear_velocity.y,
        state.linear_velocity.z,
    ] {
        writer.write_i16(quantize_i16(value, 1.0 / kMoveVelocityQuantum));
    }
    for value in [
        state.ground_normal.x,
        state.ground_normal.y,
        state.ground_normal.z,
    ] {
        writer.write_i16(quantize_i16(value, 1.0 / kMoveNormalQuantum));
    }
    for value in [
        state.ground_velocity.x,
        state.ground_velocity.y,
        state.ground_velocity.z,
    ] {
        writer.write_i16(quantize_i16(value, 1.0 / kMoveVelocityQuantum));
    }
    writer.write_u8(pack_ground(state));
}

pub fn read_character_state(reader: &mut BitReader) -> Option<CharacterState> {
    let mut position = [0i32; 3];
    for value in &mut position {
        *value = reader.read_i32()?;
    }
    let mut rotation = [0i16; 4];
    for value in &mut rotation {
        *value = reader.read_i16()?;
    }
    let mut velocity = [0i16; 3];
    for value in &mut velocity {
        *value = reader.read_i16()?;
    }
    let mut normal = [0i16; 3];
    for value in &mut normal {
        *value = reader.read_i16()?;
    }
    let mut ground_velocity = [0i16; 3];
    for value in &mut ground_velocity {
        *value = reader.read_i16()?;
    }
    let flags = reader.read_u8()?;

    let rotation_value = Quat {
        x: f32::from(rotation[0]) * kMoveRotationQuantum,
        y: f32::from(rotation[1]) * kMoveRotationQuantum,
        z: f32::from(rotation[2]) * kMoveRotationQuantum,
        w: f32::from(rotation[3]) * kMoveRotationQuantum,
    };
    if rotation_value.length_squared() < 0.5 {
        return None;
    }
    let dequant = |values: [i16; 3], quantum: f32| Vec3 {
        x: f32::from(values[0]) * quantum,
        y: f32::from(values[1]) * quantum,
        z: f32::from(values[2]) * quantum,
    };
    Some(CharacterState {
        position: Vec3 {
            x: position[0] as f32 * kMovePositionQuantum,
            y: position[1] as f32 * kMovePositionQuantum,
            z: position[2] as f32 * kMovePositionQuantum,
        },
        rotation: rotation_value.normalized(),
        linear_velocity: dequant(velocity, kMoveVelocityQuantum),
        ground_normal: dequant(normal, kMoveNormalQuantum),
        ground_velocity: dequant(ground_velocity, kMoveVelocityQuantum),
        ground: if flags & 1 != 0 {
            GroundState::OnGround
        } else {
            unpack_ground(flags & 7)
        },
        supported: flags & 8 != 0,
        on_ground: flags & 16 != 0,
        on_steep_ground: flags & 32 != 0,
    })
}

#[derive(Clone, Debug, Default)]
pub struct MoveAck {
    pub seq: u32,
    pub server_time_us: u64,
    pub reset: bool,
    pub state: CharacterState,
    pub action_id: u64,
}

#[must_use]
pub fn encode_move_ack(ack: &MoveAck) -> Vec<u8> {
    let mut writer = BitWriter::new();
    writer.write_u32(ack.seq);
    writer.write_u64(ack.server_time_us);
    writer.write_u8(u8::from(ack.reset));
    write_character_state(&mut writer, &ack.state);
    writer.take()
}

#[must_use]
pub fn decode_move_ack(payload: &[u8]) -> Option<MoveAck> {
    let mut reader = BitReader::new(payload);
    let seq = reader.read_u32()?;
    let server_time_us = reader.read_u64()?;
    let flags = reader.read_u8()?;
    if flags & 0xFE != 0 {
        return None;
    }
    let state = read_character_state(&mut reader)?;
    if !reader.at_end() {
        return None;
    }
    Some(MoveAck {
        seq,
        server_time_us,
        reset: flags & 1 != 0,
        state,
        action_id: 0,
    })
}
