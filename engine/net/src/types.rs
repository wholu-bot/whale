//! Wire identity, math value types and protocol constants.
//! Ported from `NetTypes.h`, `NetConfig.h`, and the character-state subset
//! of `physics/PhysicsTypes.h` that movement prediction carries.

pub type NetConnectionId = u32;
pub const kInvalidConnection: NetConnectionId = 0;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct NetId {
    pub slot: u32,
    pub generation: u32,
}

pub const kNetIdSlotBits: u32 = 20;
pub const kNetIdGenerationBits: u32 = 12;
pub const kNetIdSlotMask: u32 = (1 << kNetIdSlotBits) - 1;
pub const kInvalidNetId: NetId = NetId {
    slot: 0,
    generation: 0,
};

impl NetId {
    #[must_use]
    pub fn new(slot: u32, generation: u32) -> Self {
        Self {
            slot: slot & kNetIdSlotMask,
            generation: generation & ((1 << kNetIdGenerationBits) - 1),
        }
    }

    #[must_use]
    pub fn valid(self) -> bool {
        self.slot != 0
    }

    #[must_use]
    pub fn pack(self) -> u32 {
        (self.slot & kNetIdSlotMask)
            | ((self.generation & ((1 << kNetIdGenerationBits) - 1)) << kNetIdSlotBits)
    }

    #[must_use]
    pub fn unpack(packed: u32) -> Self {
        Self {
            slot: packed & kNetIdSlotMask,
            generation: (packed >> kNetIdSlotBits) & ((1 << kNetIdGenerationBits) - 1),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct TransportAddress {
    pub host: u32,
    pub port: u16,
}

impl TransportAddress {
    #[must_use]
    pub fn new(host: u32, port: u16) -> Self {
        Self { host, port }
    }

    #[must_use]
    pub fn loopback(port: u16) -> Self {
        Self {
            host: 0x7F00_0001,
            port,
        }
    }

    #[must_use]
    pub fn valid(self) -> bool {
        self.port != 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ChannelId {
    Reliable = 0,
    Unreliable = 1,
}

pub const kChannelCount: u8 = 2;

#[must_use]
pub fn channel_valid(channel: u8) -> bool {
    channel < kChannelCount
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum NetMessageType {
    Hello = 1,
    Challenge = 2,
    Auth = 3,
    Welcome = 4,
    Ready = 5,
    Reject = 6,
    Snapshot = 20,
    SnapshotAck = 21,
    ResyncRequest = 22,
    Wake = 23,
}

// Protocol constants (NetConfig.h).
pub const kNetMagic: u32 = 0x504C_4857;
pub const kNetProtocolVersion: u16 = 1;
pub const kNetProtocolHash: u32 = 0x6E65_7431;
pub const kPacketHeaderSize: usize = 30;
pub const kDefaultMtu: usize = 1200;
pub const kDefaultSnapshotPayload: usize = 1100;
pub const kMaxPacketBytes: usize = 4096;
pub const kSimulationHz: u32 = 60;
pub const kSnapshotHz: u32 = 30;
pub const kAckHistoryBits: u32 = 32;
pub const kReliableBacklogLimit: u32 = 512;
pub const kReceivedBacklogLimit: u32 = 512;
pub const kInitialCongestionWindow: u32 = 16;
pub const kMinCongestionWindow: u32 = 4;
pub const kMaxCongestionWindow: u32 = 128;
pub const kInitialSrttUs: u64 = 50_000;
pub const kInitialRttVarUs: u64 = 25_000;
pub const kInitialRtoUs: u64 = 250_000;
pub const kMinRtoUs: u64 = 100_000;
pub const kMaxRtoUs: u64 = 2_000_000;
pub const kAckDelayUs: u64 = 5_000;
pub const kHandshakeTimeoutUs: u64 = 3_000_000;
pub const kBaselineRingSize: u32 = 32;
pub const kSequenceNumberBits: u32 = 32;
pub const kSeqNumberHalf: u64 = 1u64 << (kSequenceNumberBits - 1);
pub const kSendMarginSequenceLength: u32 = kAckHistoryBits;
pub const kMaxSendMargin: u32 = 2_147_483_648 - 32 - 2;
pub const kSendMarginProbeIntervalUs: u64 = 1_000_000;

#[must_use]
pub fn can_send_with_margin(sequence_length: u32, margin: u32) -> bool {
    u64::from(sequence_length) + 1 + u64::from(margin) < kSeqNumberHalf
}

#[must_use]
pub fn fnv1a32(text: &str) -> u32 {
    let mut hash = 2_166_136_261u32;
    for byte in text.as_bytes() {
        hash ^= u32::from(*byte);
        hash = hash.wrapping_mul(16_777_619);
    }
    hash
}

// ---- small math types --------------------------------------------------------

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    pub x: f32,
    pub y: f32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec4 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

impl Vec3 {
    #[must_use]
    pub fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }
    #[must_use]
    pub fn unit_y() -> Self {
        Self {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        }
    }
    #[must_use]
    pub fn unit_z() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        }
    }
    #[must_use]
    pub fn dot(self, other: Self) -> f32 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }
    #[must_use]
    pub fn cross(self, other: Self) -> Self {
        Self {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }
    #[must_use]
    pub fn length_squared(self) -> f32 {
        self.dot(self)
    }
    #[must_use]
    pub fn normalized(self) -> Self {
        let length = self.length_squared().sqrt();
        if length > 0.0 && length.is_finite() {
            Self {
                x: self.x / length,
                y: self.y / length,
                z: self.z / length,
            }
        } else {
            Self::default()
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

impl Default for Quat {
    fn default() -> Self {
        Self::identity()
    }
}

impl Quat {
    #[must_use]
    pub fn identity() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        }
    }

    #[must_use]
    pub fn length_squared(self) -> f32 {
        self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w
    }

    #[must_use]
    pub fn normalized(self) -> Self {
        let length = self.length_squared().sqrt();
        if length > 0.0 && length.is_finite() {
            Self {
                x: self.x / length,
                y: self.y / length,
                z: self.z / length,
                w: self.w / length,
            }
        } else {
            Self::identity()
        }
    }

    /// Rotate a vector by this (assumed normalized) quaternion.
    #[must_use]
    pub fn rotate(self, value: Vec3) -> Vec3 {
        let q = self.normalized();
        let u = Vec3 {
            x: q.x,
            y: q.y,
            z: q.z,
        };
        // v' = v + w * t + cross(u, t), where t = 2 * cross(u, v).
        let cross = u.cross(value);
        let t = Vec3 {
            x: 2.0 * cross.x,
            y: 2.0 * cross.y,
            z: 2.0 * cross.z,
        };
        let u_cross_t = u.cross(t);
        Vec3 {
            x: value.x + q.w * t.x + u_cross_t.x,
            y: value.y + q.w * t.y + u_cross_t.y,
            z: value.z + q.w * t.z + u_cross_t.z,
        }
    }

    #[must_use]
    pub fn slerp(a: Self, b: Self, t: f32) -> Self {
        let a = a.normalized();
        let mut b = b.normalized();
        let mut dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
        if dot < 0.0 {
            b = Self {
                x: -b.x,
                y: -b.y,
                z: -b.z,
                w: -b.w,
            };
            dot = -dot;
        }
        if dot > 0.9995 {
            return Self {
                x: a.x + t * (b.x - a.x),
                y: a.y + t * (b.y - a.y),
                z: a.z + t * (b.z - a.z),
                w: a.w + t * (b.w - a.w),
            }
            .normalized();
        }
        let theta = dot.clamp(-1.0, 1.0).acos();
        let sin_theta = theta.sin();
        if sin_theta.abs() < 1e-6 {
            return a;
        }
        let wa = ((1.0 - t) * theta).sin() / sin_theta;
        let wb = (t * theta).sin() / sin_theta;
        Self {
            x: a.x * wa + b.x * wb,
            y: a.y * wa + b.y * wb,
            z: a.z * wa + b.z * wb,
            w: a.w * wa + b.w * wb,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GroundState {
    NotSupported,
    InAir,
    OnGround,
    OnSteepGround,
}

#[derive(Clone, Debug)]
pub struct CharacterState {
    pub position: Vec3,
    pub rotation: Quat,
    pub linear_velocity: Vec3,
    pub ground_normal: Vec3,
    pub ground_velocity: Vec3,
    pub ground: GroundState,
    pub supported: bool,
    pub on_ground: bool,
    pub on_steep_ground: bool,
}

impl Default for CharacterState {
    fn default() -> Self {
        Self {
            position: Vec3::default(),
            rotation: Quat::identity(),
            linear_velocity: Vec3::default(),
            ground_normal: Vec3::unit_y(),
            ground_velocity: Vec3::default(),
            ground: GroundState::InAir,
            supported: false,
            on_ground: false,
            on_steep_ground: false,
        }
    }
}
