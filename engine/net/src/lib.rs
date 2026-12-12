//! Whale networking port, split by concern:
//! `types`, `bitstream`, `packet`, `transport` (loopback), `handshake`,
//! `connection` (reliable/unreliable), `session` (client/server facades),
//! `time` (clock estimator + interpolator), `movement` (quantized inputs),
//! `prediction` (client reconcile + authority), `resim` (forced-resim
//! scheduler), `interest`, `replication`, `lagcomp`, `metrics`.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]

pub mod bitstream;
pub mod clockguard;
pub mod connection;
pub mod ffi;
pub mod handshake;
pub mod interest;
pub mod lagcomp;
pub mod metrics;
pub mod movement;
pub mod override_chain;
pub mod packet;
pub mod prediction;
pub mod profile_state;
pub mod replication;
pub mod resim;
pub mod session;
pub mod simmatrix;
pub mod soak;
pub mod time;
pub mod traceparent;
pub mod transport;
pub mod types;

pub use bitstream::{BitReader, BitWriter};
pub use clockguard::{
    NetSoakClockGuard, NetSoakClockStats, net_soak_clock_guard_enabled, net_soak_clock_guard_epoch,
    net_soak_clock_stats, reset_net_soak_clock_stats, set_net_soak_clock_guard_enabled,
};
pub use connection::{NetConnection, NetConnectionStats, NetMessage};
pub use handshake::{
    AuthMessage, ChallengeMessage, HandshakeRejectReason, HandshakeState, HandshakeWireRole,
    HelloMessage, ReadyMessage, RejectMessage, WelcomeMessage, decode_auth, decode_challenge,
    decode_hello, decode_ready, decode_reject, decode_welcome, encode_auth, encode_challenge,
    encode_hello, encode_ready, encode_reject, encode_welcome, is_supported_handshake_type,
    make_auth_token, mix_u64,
};
pub use interest::{
    InterestCullTracker, InterestEntity, InterestGrid, InterestSettings, InterestView,
    interest_query_bruteforce,
};
pub use lagcomp::{
    CapsuleHistory, CapsuleTransform, HitClaim, HitRejectReason, HitValidation,
    HitValidationMetrics, HitValidator, HitscanRequest, PlayerId, Ray, RewindPolicy, RewindSample,
    RewindTargetTime, compute_rewind_time, raycast_capsule,
};
pub use metrics::{PercentileSummary, summarize_percentiles};
pub use movement::{
    MOVE_BUTTON_CROUCH, MOVE_BUTTON_FIRE, MOVE_BUTTON_JUMP, MOVE_BUTTON_SPRINT, MoveAck,
    MoveCommand, MoveConfig, MoveInput, MoveRejectReason, command_pitch_deg, command_rotation,
    command_yaw_deg, decode_move_ack, decode_move_bundle, decode_move_command, encode_move_ack,
    encode_move_bundle, encode_move_command, make_move_command, move_direction,
    read_character_state, shortest_angle_deg, validate_move_command, write_character_state,
};
pub use override_chain::{
    K_DEFAULT_PREDICT_ACCESS_CVAR, OverrideWrite, OverrideWriteChain, PredictAccessPolicy,
    PredictAccessPolicyGuard,
};
pub use packet::{
    PACKET_FLAG_ACK_ONLY, PACKET_FLAG_RELIABLE, PacketDecodeError, PacketHeader, decode_packet,
    encode_packet, has_packet_flag,
};
pub use prediction::{
    Authority, KinematicMotor, PredictedMotor, PredictionClient, PredictionClientStats,
    PredictionConfig, ReconcileResult,
};
pub use profile_state::{NetProfileRecorder, NetProfileState};
pub use replication::{
    BandwidthBudget, BandwidthSettings, DecodedRecord, DecodedSnapshot, DormancyState,
    DormancyTracker, NetEntityState, NetIdAllocator, PriorityInput, PriorityWeights,
    QuantizedEntity, ReplicationClient, ReplicationServer, SendBucket, SendRateLadder,
    SnapshotRecordView, TeamRelevance, decode_snapshot, decode_snapshot_ack, decode_wake,
    encode_snapshot_ack, encode_wake, normalized_proportion, prioritize, priority_score,
    quantize_state, send_bucket, send_due, send_interval, state_from_quantized,
};
pub use resim::{ForcedResimConfig, ForcedResimScheduler, kInvalidFrame};
pub use session::{NetClient, NetClientConfig, NetServer, NetServerConfig, NetServerPeer};
pub use simmatrix::{
    K_NET_SIM_PROFILE_COUNT, K_NET_SIM_PROFILES, NetLane, NetSimChannel, NetSimPacket,
    NetSimProfile, NetSimStats, SplitMix64, find_net_sim_profile,
};
pub use soak::{SoakClientReport, SoakConfig, SoakReport, SoakSample, run_soak, soak_report_csv};
pub use time::{NetClockEstimator, NetInterpolator};
pub use traceparent::{TraceSpanContext, format_traceparent, parse_traceparent};
pub use transport::{
    LoopbackConfig, LoopbackNetwork, LoopbackTransport, NetTransport, TransportEvent,
    TransportEventType, TransportStats,
};
pub use types::{
    ChannelId, CharacterState, GroundState, NetConnectionId, NetId, NetMessageType, Quat,
    TransportAddress, Vec2, Vec3, Vec4, can_send_with_margin, channel_valid, fnv1a32,
    kInvalidConnection, kInvalidNetId, kMaxPacketBytes, kNetIdSlotMask, kPacketHeaderSize,
};

#[cfg(test)]
mod tests;
