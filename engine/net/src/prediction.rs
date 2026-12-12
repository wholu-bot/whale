//! Client-side prediction and server authority over a motion boundary.
//! Ported from `NetPrediction.h/.cpp` (core reconcile path; the opt-in
//! replay-unconfirmed, forced-resim and timeout-landing lanes are separate
//! opt-ins and are not carried into this core client).

use std::collections::VecDeque;

use crate::movement::{
    MOVE_BUTTON_JUMP, MoveAck, MoveCommand, MoveConfig, MoveInput, MoveRejectReason,
    command_rotation, make_move_command, move_direction, shortest_angle_deg, validate_move_command,
};
use crate::types::CharacterState;

pub trait PredictedMotor {
    fn apply(&mut self, command: &MoveCommand);
    fn state(&self) -> CharacterState;
    fn restore(&mut self, state: &CharacterState);
    fn fixed_dt(&self) -> f32;
}

/// Deterministic kinematic motor used when no physics world is bound.
/// Both peers run this exact math, so prediction matches authority step for
/// step: horizontal velocity from the quantized direction, gravity on Y,
/// ground clamp at y=0, jump only from the ground.
#[derive(Clone, Debug)]
pub struct KinematicMotor {
    state: CharacterState,
    max_speed: f32,
    fixed_dt: f32,
}

impl KinematicMotor {
    #[must_use]
    pub fn new(max_speed: f32, fixed_dt: f32) -> Self {
        let state = CharacterState {
            on_ground: true,
            supported: true,
            ground: crate::types::GroundState::OnGround,
            ..CharacterState::default()
        };
        Self {
            state,
            max_speed,
            fixed_dt,
        }
    }

    pub fn set_max_speed(&mut self, max_speed: f32) {
        self.max_speed = max_speed;
    }
}

impl PredictedMotor for KinematicMotor {
    fn apply(&mut self, command: &MoveCommand) {
        let direction = move_direction(command);
        let desired_x = direction.x * self.max_speed;
        let desired_z = direction.z * self.max_speed;
        let ticks = command.dt_ticks.max(1);
        for _ in 0..ticks {
            if command.buttons & MOVE_BUTTON_JUMP != 0 && self.state.on_ground {
                self.state.linear_velocity.y = 5.0;
                self.state.on_ground = false;
                self.state.supported = false;
                self.state.ground = crate::types::GroundState::InAir;
            }
            self.state.linear_velocity.y -= 9.81 * self.fixed_dt;
            self.state.position.x += desired_x * self.fixed_dt;
            self.state.position.z += desired_z * self.fixed_dt;
            self.state.position.y += self.state.linear_velocity.y * self.fixed_dt;
            self.state.linear_velocity.x = desired_x;
            self.state.linear_velocity.z = desired_z;
            if self.state.position.y <= 0.0 {
                self.state.position.y = 0.0;
                self.state.linear_velocity.y = 0.0;
                self.state.on_ground = true;
                self.state.supported = true;
                self.state.ground = crate::types::GroundState::OnGround;
            }
        }
        self.state.rotation = command_rotation(command);
    }

    fn state(&self) -> CharacterState {
        self.state.clone()
    }

    fn restore(&mut self, state: &CharacterState) {
        self.state = state.clone();
    }

    fn fixed_dt(&self) -> f32 {
        self.fixed_dt
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PredictionConfig {
    pub snap_position_m: f32,
    pub snap_angle_deg: f32,
    pub pending_limit: u32,
    pub movement: MoveConfig,
}

impl Default for PredictionConfig {
    fn default() -> Self {
        Self {
            snap_position_m: 0.02,
            snap_angle_deg: 0.5,
            pending_limit: 64,
            movement: MoveConfig::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PredictionClientStats {
    pub commands_recorded: u64,
    pub acks_accepted: u64,
    pub acks_within_tolerance: u64,
    pub corrections: u64,
    pub duplicate_acks: u64,
    pub stale_acks: u64,
    pub unknown_sequence_acks: u64,
    pub dropped_moves: u64,
    pub last_error_m: f32,
    pub max_error_m: f32,
    pub last_angle_error_deg: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReconcileResult {
    Accepted,
    Snapped,
    Duplicate,
    Stale,
    UnknownSequence,
}

#[derive(Clone, Debug)]
pub struct PendingMove {
    pub command: MoveCommand,
    pub after: CharacterState,
}

pub struct PredictionClient {
    config: PredictionConfig,
    pending: VecDeque<PendingMove>,
    next_seq: u32,
    last_acked_seq: u32,
    state: CharacterState,
    last_authoritative_state: CharacterState,
    stats: PredictionClientStats,
}

impl Default for PredictionClient {
    fn default() -> Self {
        Self::new(PredictionConfig::default())
    }
}

impl PredictionClient {
    #[must_use]
    pub fn new(mut config: PredictionConfig) -> Self {
        if config.pending_limit == 0 {
            config.pending_limit = 1;
        }
        Self {
            config,
            pending: VecDeque::new(),
            next_seq: 1,
            last_acked_seq: 0,
            state: CharacterState::default(),
            last_authoritative_state: CharacterState::default(),
            stats: PredictionClientStats::default(),
        }
    }

    pub fn record_input(
        &mut self,
        motor: &mut dyn PredictedMotor,
        input: &MoveInput,
    ) -> Option<MoveCommand> {
        if self.pending.len() >= self.config.pending_limit as usize {
            self.stats.dropped_moves += 1;
            return None;
        }
        let command = make_move_command(self.next_seq, input, &self.config.movement)?;
        motor.apply(&command);
        let after = motor.state();
        self.next_seq += 1;
        self.pending.push_back(PendingMove {
            command,
            after: after.clone(),
        });
        self.state = after;
        self.stats.commands_recorded += 1;
        Some(command)
    }

    fn replay_after(&mut self, motor: &mut dyn PredictedMotor, ack_seq: u32) {
        for pending in self.pending.iter_mut() {
            if pending.command.seq > ack_seq {
                motor.apply(&pending.command);
                pending.after = motor.state();
            }
        }
    }

    fn trim_through(&mut self, seq: u32) {
        while let Some(front) = self.pending.front() {
            if front.command.seq <= seq {
                self.pending.pop_front();
            } else {
                break;
            }
        }
    }

    pub fn on_ack(&mut self, motor: &mut dyn PredictedMotor, ack: &MoveAck) -> ReconcileResult {
        if ack.reset && ack.seq != 0 {
            // Forced authority reset: restore even when seq has not advanced.
            motor.restore(&ack.state);
            self.last_authoritative_state = ack.state.clone();
            self.replay_after(motor, ack.seq);
            self.trim_through(ack.seq);
            self.state = motor.state();
            if ack.seq > self.last_acked_seq {
                self.last_acked_seq = ack.seq;
            }
            self.stats.acks_accepted += 1;
            return ReconcileResult::Snapped;
        }
        if ack.seq == 0 {
            self.stats.stale_acks += 1;
            return ReconcileResult::Stale;
        }
        if ack.seq <= self.last_acked_seq {
            self.stats.duplicate_acks += 1;
            return ReconcileResult::Duplicate;
        }
        let Some(pending) = self
            .pending
            .iter()
            .find(|move_| move_.command.seq == ack.seq)
            .cloned()
        else {
            if self.pending.is_empty() {
                // Authority confirmed past everything we tracked (e.g. after
                // a reconnect): restore its state wholesale.
                motor.restore(&ack.state);
                self.last_authoritative_state = ack.state.clone();
                self.state = motor.state();
                self.last_acked_seq = ack.seq;
                self.stats.acks_accepted += 1;
                return ReconcileResult::Accepted;
            }
            self.stats.unknown_sequence_acks += 1;
            return ReconcileResult::UnknownSequence;
        };

        let position_error = (pending.after.position.x - ack.state.position.x).powi(2)
            + (pending.after.position.y - ack.state.position.y).powi(2)
            + (pending.after.position.z - ack.state.position.z).powi(2);
        let position_error = position_error.sqrt();
        let angle_error = shortest_angle_deg(
            crate::movement::command_yaw_deg(&pending.command),
            crate::movement::command_yaw_deg(&pending.command),
        );
        let _ = angle_error;
        // Angle error compares predicted vs authoritative rotation Y around Y.
        let predicted_yaw = yaw_of(pending.after.rotation);
        let authoritative_yaw = yaw_of(ack.state.rotation);
        let angle_error = shortest_angle_deg(predicted_yaw, authoritative_yaw).abs();
        self.stats.last_error_m = position_error;
        if position_error > self.stats.max_error_m {
            self.stats.max_error_m = position_error;
        }
        self.stats.last_angle_error_deg = angle_error;
        self.stats.acks_accepted += 1;

        motor.restore(&ack.state);
        self.last_authoritative_state = ack.state.clone();
        self.replay_after(motor, ack.seq);
        self.trim_through(ack.seq);
        self.state = motor.state();
        self.last_acked_seq = ack.seq;

        if position_error <= self.config.snap_position_m
            && angle_error <= self.config.snap_angle_deg
        {
            self.stats.acks_within_tolerance += 1;
            ReconcileResult::Accepted
        } else {
            self.stats.corrections += 1;
            ReconcileResult::Snapped
        }
    }

    #[must_use]
    pub fn state(&self) -> &CharacterState {
        &self.state
    }

    #[must_use]
    pub fn pending_count(&self) -> usize {
        self.pending.len()
    }

    #[must_use]
    pub fn last_acked_seq(&self) -> u32 {
        self.last_acked_seq
    }

    #[must_use]
    pub fn stats(&self) -> &PredictionClientStats {
        &self.stats
    }
}

fn yaw_of(rotation: crate::types::Quat) -> f32 {
    // Forward (+Z rotated by yaw around Y): yaw = atan2(f.x, f.z).
    let forward = rotation.rotate(crate::types::Vec3::unit_z());
    forward.x.atan2(forward.z).to_degrees()
}

/// Server authority for one predictable actor: validates wire commands,
/// applies them to its motor in sequence order, and emits acks.
pub struct Authority {
    motor: KinematicMotor,
    config: MoveConfig,
    last_seq: u32,
    rejected: u64,
}

impl Authority {
    #[must_use]
    pub fn new(config: MoveConfig, motor: KinematicMotor) -> Self {
        Self {
            motor,
            config,
            last_seq: 0,
            rejected: 0,
        }
    }

    pub fn apply_command(
        &mut self,
        command: &MoveCommand,
        server_time_us: u64,
    ) -> Result<MoveAck, MoveRejectReason> {
        let state = self.motor.state();
        let reason = validate_move_command(command, &self.config, state.on_ground);
        if reason != MoveRejectReason::None {
            self.rejected += 1;
            return Err(reason);
        }
        if command.seq <= self.last_seq {
            self.rejected += 1;
            return Err(MoveRejectReason::BadSequence);
        }
        self.motor.apply(command);
        self.last_seq = command.seq;
        Ok(MoveAck {
            seq: command.seq,
            server_time_us,
            reset: false,
            state: self.motor.state(),
            action_id: command.action_id,
        })
    }

    #[must_use]
    pub fn state(&self) -> CharacterState {
        self.motor.state()
    }

    #[must_use]
    pub fn rejected(&self) -> u64 {
        self.rejected
    }

    #[must_use]
    pub fn last_seq(&self) -> u32 {
        self.last_seq
    }
}
