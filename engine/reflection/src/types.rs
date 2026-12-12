//! Reflection metadata types. Ported from `Reflection.h` / `Reflect.h`.
//! Flags are bitsets, kinds are `u8` tags, and vector/quaternion/matrix field
//! payloads are plain float arrays so field access can work on byte buffers
//! without any raw pointer.

use std::ops::{BitAnd, BitOr};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TypeFlags(pub u32);

impl TypeFlags {
    pub const None: Self = Self(0);
    pub const Struct: Self = Self(1 << 0);
    pub const Class: Self = Self(1 << 1);
    pub const Enum: Self = Self(1 << 2);
    pub const Component: Self = Self(1 << 3);
    pub const Serializable: Self = Self(1 << 4);
    pub const EditorOnly: Self = Self(1 << 5);
    pub const Abstract: Self = Self(1 << 6);
    pub const Native: Self = Self(1 << 7);

    #[must_use]
    pub fn contains(self, flag: Self) -> bool {
        self.0 & flag.0 == flag.0
    }
}

impl BitOr for TypeFlags {
    type Output = Self;
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}
impl BitAnd for TypeFlags {
    type Output = Self;
    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

pub const TYPE_CATEGORY_MASK: TypeFlags =
    TypeFlags(TypeFlags::Struct.0 | TypeFlags::Class.0 | TypeFlags::Enum.0);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FieldFlags(pub u32);

impl FieldFlags {
    pub const None: Self = Self(0);
    pub const Serialize: Self = Self(1 << 0);
    pub const Editor: Self = Self(1 << 1);
    pub const ReadOnly: Self = Self(1 << 2);
    pub const Range: Self = Self(1 << 3);
    pub const Transient: Self = Self(1 << 4);

    #[must_use]
    pub fn contains(self, flag: Self) -> bool {
        self.0 & flag.0 == flag.0
    }
}

impl BitOr for FieldFlags {
    type Output = Self;
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}
impl BitAnd for FieldFlags {
    type Output = Self;
    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum FieldKind {
    Auto = 0,
    Bool = 1,
    Int8 = 2,
    Int16 = 3,
    Int32 = 4,
    Int64 = 5,
    UInt8 = 6,
    UInt16 = 7,
    UInt32 = 8,
    UInt64 = 9,
    Float = 10,
    Double = 11,
    Vec2 = 12,
    Vec3 = 13,
    Vec4 = 14,
    Quat = 15,
    Mat4 = 16,
    String = 17,
    Entity = 18,
    Asset = 19,
    Enum = 20,
    Custom = 21,
}

impl FieldKind {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Bool => "bool",
            Self::Int8 => "int8",
            Self::Int16 => "int16",
            Self::Int32 => "int32",
            Self::Int64 => "int64",
            Self::UInt8 => "uint8",
            Self::UInt16 => "uint16",
            Self::UInt32 => "uint32",
            Self::UInt64 => "uint64",
            Self::Float => "float",
            Self::Double => "double",
            Self::Vec2 => "vec2",
            Self::Vec3 => "vec3",
            Self::Vec4 => "vec4",
            Self::Quat => "quat",
            Self::Mat4 => "mat4",
            Self::String => "string",
            Self::Entity => "entity",
            Self::Asset => "asset",
            Self::Enum => "enum",
            Self::Custom => "custom",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2(pub [f32; 2]);
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3(pub [f32; 3]);
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec4(pub [f32; 4]);
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Quat(pub [f32; 4]);
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Mat4(pub [f32; 16]);

#[derive(Clone, Debug)]
pub struct FieldInfo {
    pub name: String,
    pub type_name: String,
    pub offset: u32,
    pub size: u32,
    pub alignment: u32,
    pub abi_offset: u32,
    pub abi_size: u32,
    pub element_count: u32,
    pub kind: FieldKind,
    pub flags: FieldFlags,
    pub range_min: f64,
    pub range_max: f64,
}

impl Default for FieldInfo {
    fn default() -> Self {
        Self {
            name: String::new(),
            type_name: String::new(),
            offset: 0,
            size: 0,
            alignment: 1,
            abi_offset: 0,
            abi_size: 0,
            element_count: 1,
            kind: FieldKind::Custom,
            flags: FieldFlags::None,
            range_min: 0.0,
            range_max: 0.0,
        }
    }
}

impl FieldInfo {
    #[must_use]
    pub fn has_flag(&self, flag: FieldFlags) -> bool {
        self.flags.contains(flag)
    }

    #[must_use]
    pub fn byte_size(&self) -> u32 {
        self.size.saturating_mul(self.element_count)
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EnumEntry {
    pub name: String,
    pub value: i64,
}

pub type TypeId = u64;
pub const kInvalidTypeId: TypeId = 0;

#[derive(Clone, Debug)]
pub struct TypeInfo {
    pub id: TypeId,
    pub name: String,
    pub size: u32,
    pub alignment: u32,
    pub flags: TypeFlags,
    pub base_id: TypeId,
    pub base_name: String,
    pub fields: Vec<FieldInfo>,
    pub enumerators: Vec<EnumEntry>,
    pub schema_hash: u64,
}

impl Default for TypeInfo {
    fn default() -> Self {
        Self {
            id: kInvalidTypeId,
            name: String::new(),
            size: 0,
            alignment: 1,
            flags: TypeFlags::None,
            base_id: kInvalidTypeId,
            base_name: String::new(),
            fields: Vec::new(),
            enumerators: Vec::new(),
            schema_hash: 0,
        }
    }
}

impl TypeInfo {
    #[must_use]
    pub fn has_flag(&self, flag: TypeFlags) -> bool {
        self.flags.contains(flag)
    }

    #[must_use]
    pub fn is_enum(&self) -> bool {
        self.has_flag(TypeFlags::Enum)
    }

    #[must_use]
    pub fn is_struct(&self) -> bool {
        self.has_flag(TypeFlags::Struct)
            || self.has_flag(TypeFlags::Class)
            || self.has_flag(TypeFlags::Component)
    }

    #[must_use]
    pub fn find_field(&self, name: &str) -> Option<&FieldInfo> {
        self.fields.iter().find(|field| field.name == name)
    }

    #[must_use]
    pub fn find_enumerator(&self, name: &str) -> Option<&EnumEntry> {
        self.enumerators.iter().find(|entry| entry.name == name)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RegistrationError {
    None,
    InvalidName,
    InvalidSize,
    InvalidAlignment,
    InvalidFlags,
    InvalidField,
    DuplicateField,
    DuplicateType,
    TypeIdCollision,
    InvalidEnum,
    InvalidRange,
}

impl RegistrationError {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::InvalidName => "invalid-name",
            Self::InvalidSize => "invalid-size",
            Self::InvalidAlignment => "invalid-alignment",
            Self::InvalidFlags => "invalid-flags",
            Self::InvalidField => "invalid-field",
            Self::DuplicateField => "duplicate-field",
            Self::DuplicateType => "duplicate-type",
            Self::TypeIdCollision => "type-id-collision",
            Self::InvalidEnum => "invalid-enum",
            Self::InvalidRange => "invalid-range",
        }
    }
}

/// Registration outcome. `type_id` replaces the C++ returned `TypeInfo*`:
/// the registry keeps every registered type addressable by id for the life
/// of the process, and a caller that needs the metadata asks `find_type`.
#[derive(Clone, Debug)]
pub struct RegistrationResult {
    pub error: RegistrationError,
    pub type_id: Option<TypeId>,
    pub message: String,
}

impl RegistrationResult {
    #[must_use]
    pub fn ok(&self) -> bool {
        self.error == RegistrationError::None
    }
}
