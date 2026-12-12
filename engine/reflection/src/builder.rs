//! Type builder. Ported from `Reflect.h` / `Reflect.cpp`.
//! Offsets are supplied by the caller (e.g. with `std::mem::offset_of!` at
//! the registration site), sizes/alignments come from `size_of`/`align_of`.

use crate::layout::{assign_abi_layout, compute_schema_hash, hash_type_name};
use crate::types::{
    EnumEntry, FieldFlags, FieldInfo, FieldKind, Mat4, Quat, TypeFlags, TypeId, TypeInfo, Vec2,
    Vec3, Vec4, kInvalidTypeId,
};

/// Classifies a Rust type into a field kind. Implement for domain handles;
/// enum-like newtypes pass their kind explicitly to the builder instead.
pub trait FieldKindOf {
    const KIND: FieldKind;
}

macro_rules! kind_of {
    ($($ty:ty => $kind:expr),* $(,)?) => {
        $(impl FieldKindOf for $ty { const KIND: FieldKind = $kind; })*
    };
}

kind_of! {
    bool => FieldKind::Bool,
    i8 => FieldKind::Int8,
    i16 => FieldKind::Int16,
    i32 => FieldKind::Int32,
    i64 => FieldKind::Int64,
    u8 => FieldKind::UInt8,
    u16 => FieldKind::UInt16,
    u32 => FieldKind::UInt32,
    u64 => FieldKind::UInt64,
    f32 => FieldKind::Float,
    f64 => FieldKind::Double,
    Vec2 => FieldKind::Vec2,
    Vec3 => FieldKind::Vec3,
    Vec4 => FieldKind::Vec4,
    Quat => FieldKind::Quat,
    Mat4 => FieldKind::Mat4,
    String => FieldKind::String,
}

#[derive(Clone, Debug)]
pub struct FieldOptions {
    pub flags: FieldFlags,
    pub kind: FieldKind,
    pub type_name: String,
    pub range_min: f64,
    pub range_max: f64,
    pub element_count: u32,
}

impl Default for FieldOptions {
    fn default() -> Self {
        Self {
            flags: FieldFlags::Serialize,
            kind: FieldKind::Auto,
            type_name: String::new(),
            range_min: 0.0,
            range_max: 0.0,
            element_count: 0,
        }
    }
}

impl FieldOptions {
    #[must_use]
    pub fn with_flags(flags: FieldFlags) -> Self {
        Self {
            flags,
            ..Self::default()
        }
    }

    #[must_use]
    pub fn ranged(flags: FieldFlags, min: f64, max: f64) -> Self {
        Self {
            flags: FieldFlags(flags.0 | FieldFlags::Range.0),
            range_min: min,
            range_max: max,
            ..Self::default()
        }
    }

    #[must_use]
    pub fn with_kind(mut self, kind: FieldKind) -> Self {
        self.kind = kind;
        self
    }

    #[must_use]
    pub fn with_type_name(mut self, type_name: impl Into<String>) -> Self {
        self.type_name = type_name.into();
        self
    }

    #[must_use]
    pub fn with_elements(mut self, count: u32) -> Self {
        self.element_count = count;
        self
    }
}

pub fn make_field_info(
    name: impl Into<String>,
    offset: usize,
    size: usize,
    alignment: usize,
    kind: FieldKind,
    options: FieldOptions,
) -> FieldInfo {
    FieldInfo {
        name: name.into(),
        type_name: options.type_name,
        offset: offset as u32,
        size: size as u32,
        alignment: alignment as u32,
        abi_offset: 0,
        abi_size: 0,
        element_count: if options.element_count == 0 {
            1
        } else {
            options.element_count
        },
        kind,
        flags: options.flags,
        range_min: options.range_min,
        range_max: options.range_max,
    }
}

pub struct TypeBuilder {
    name: String,
    id: TypeId,
    size: u32,
    alignment: u32,
    flags: TypeFlags,
    base_id: TypeId,
    base_name: String,
    fields: Vec<FieldInfo>,
    enumerators: Vec<EnumEntry>,
}

impl TypeBuilder {
    #[must_use]
    pub fn new(name: impl Into<String>, size: usize, alignment: usize) -> Self {
        Self::with_flags(name, size, alignment, TypeFlags::Struct)
    }

    #[must_use]
    pub fn with_flags(
        name: impl Into<String>,
        size: usize,
        alignment: usize,
        flags: TypeFlags,
    ) -> Self {
        Self {
            name: name.into(),
            id: kInvalidTypeId,
            size: size as u32,
            alignment: alignment as u32,
            flags,
            base_id: kInvalidTypeId,
            base_name: String::new(),
            fields: Vec::new(),
            enumerators: Vec::new(),
        }
    }

    pub fn id(mut self, value: TypeId) -> Self {
        self.id = value;
        self
    }

    /// Setting a category flag (struct/class/enum) replaces the previous one.
    pub fn flags(mut self, value: TypeFlags) -> Self {
        use crate::types::TYPE_CATEGORY_MASK;
        if value.contains(TypeFlags::Struct)
            || value.contains(TypeFlags::Class)
            || value.contains(TypeFlags::Enum)
        {
            self.flags = TypeFlags(self.flags.0 & !TYPE_CATEGORY_MASK.0);
        }
        self.flags = TypeFlags(self.flags.0 | value.0);
        self
    }

    pub fn base(mut self, name: impl Into<String>) -> Self {
        let name = name.into();
        self.base_id = hash_type_name(&name);
        self.base_name = name;
        self
    }

    pub fn base_with_id(mut self, id: TypeId, name: impl Into<String>) -> Self {
        self.base_id = id;
        self.base_name = name.into();
        self
    }

    pub fn enumerator(mut self, name: impl Into<String>, value: i64) -> Self {
        self.enumerators.push(EnumEntry {
            name: name.into(),
            value,
        });
        self
    }

    pub fn enumerators(mut self, entries: Vec<EnumEntry>) -> Self {
        self.enumerators = entries;
        self
    }

    pub fn add_field(mut self, field: FieldInfo) -> Self {
        self.fields.push(field);
        self
    }

    /// Adds a field of Rust type `T` at a caller-supplied byte `offset`
    /// (typically `std::mem::offset_of!(Owner, member)`).
    pub fn field<T: FieldKindOf>(
        self,
        name: impl Into<String>,
        offset: usize,
        options: FieldOptions,
    ) -> Self {
        let kind = if options.kind == FieldKind::Auto {
            T::KIND
        } else {
            options.kind
        };
        self.add_field(make_field_info(
            name,
            offset,
            std::mem::size_of::<T>(),
            std::mem::align_of::<T>(),
            kind,
            options,
        ))
    }

    /// Escape hatch: explicit kind, size and alignment.
    pub fn field_raw(
        self,
        name: impl Into<String>,
        offset: usize,
        size: usize,
        alignment: usize,
        kind: FieldKind,
        options: FieldOptions,
    ) -> Self {
        self.add_field(make_field_info(
            name, offset, size, alignment, kind, options,
        ))
    }

    #[must_use]
    pub fn build(&self) -> TypeInfo {
        let mut info = TypeInfo {
            id: if self.id == kInvalidTypeId {
                hash_type_name(&self.name)
            } else {
                self.id
            },
            name: self.name.clone(),
            size: self.size,
            alignment: self.alignment,
            flags: self.flags,
            base_id: self.base_id,
            base_name: self.base_name.clone(),
            fields: self.fields.clone(),
            enumerators: self.enumerators.clone(),
            schema_hash: 0,
        };
        assign_abi_layout(&mut info);
        info.schema_hash = compute_schema_hash(&info);
        info
    }

    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    #[must_use]
    pub fn field_count(&self) -> usize {
        self.fields.len()
    }
}
