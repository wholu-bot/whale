//! Type-name hashing, portable ABI layout and schema hashing.
//! Ported from the free functions in `Registry.cpp`.

use crate::types::{FieldKind, TypeId, TypeInfo, kInvalidTypeId};

const FNV_OFFSET: u64 = 14695981039346656037;
const FNV_PRIME: u64 = 1099511628211;

fn mix_byte(hash: u64, value: u8) -> u64 {
    (hash ^ u64::from(value)).wrapping_mul(FNV_PRIME)
}

fn mix_u64(mut hash: u64, value: u64) -> u64 {
    for index in 0..8 {
        hash = mix_byte(hash, ((value >> (index * 8)) & 0xFF) as u8);
    }
    hash
}

fn mix_string(hash: u64, value: &str) -> u64 {
    let hash = mix_u64(hash, value.len() as u64);
    value.bytes().fold(hash, mix_byte)
}

/// FNV-1a over the exact UTF-8 bytes; zero is remapped to one (invalid).
#[must_use]
pub fn hash_type_name(name: &str) -> TypeId {
    let hash = name.bytes().fold(FNV_OFFSET, mix_byte);
    if hash == kInvalidTypeId { 1 } else { hash }
}

/// Fixed width of a kind in the native object layout, or 0 when the kind
/// carries its own width (custom/enum, and string whose container width is
/// a host detail): those are validated separately.
#[must_use]
pub fn fixed_size_for_kind(kind: FieldKind) -> u32 {
    match kind {
        FieldKind::Bool => 1,
        FieldKind::Int8 | FieldKind::UInt8 => 1,
        FieldKind::Int16 | FieldKind::UInt16 => 2,
        FieldKind::Int32 | FieldKind::UInt32 => 4,
        FieldKind::Int64 | FieldKind::UInt64 => 8,
        FieldKind::Float => 4,
        FieldKind::Double => 8,
        FieldKind::Vec2 => 8,
        FieldKind::Vec3 => 12,
        FieldKind::Vec4 => 16,
        FieldKind::Quat => 16,
        FieldKind::Mat4 => 64,
        FieldKind::Entity => 4,
        FieldKind::Asset => 8,
        _ => 0,
    }
}

/// Portable width as the generated bindings see it: a string is the 8-byte
/// handle handed to the scripting layer, not the container it stands in for.
#[must_use]
fn abi_size_for_kind(kind: FieldKind) -> u32 {
    if kind == FieldKind::String {
        return 8;
    }
    fixed_size_for_kind(kind)
}

/// Fills `abi_offset`/`abi_size` in declaration order with C-struct
/// accumulation. Native layout is left untouched.
pub fn assign_abi_layout(ty: &mut TypeInfo) {
    let mut offset = 0u32;
    for field in &mut ty.fields {
        let mut width = abi_size_for_kind(field.kind);
        if width == 0 {
            width = field.size; // custom / enum: validated native width
        }
        let alignment = field.alignment.clamp(1, 8);
        offset = (offset + alignment - 1) & !(alignment - 1);
        field.abi_offset = offset;
        field.abi_size = width;
        offset += (u64::from(width) * u64::from(field.element_count.max(1))) as u32;
    }
}

/// Deterministic hash over name, layout, base, fields (portable ABI layout)
/// and enumerators. Bindgen pins generated files to this value.
#[must_use]
pub fn compute_schema_hash(ty: &TypeInfo) -> u64 {
    let mut hash = FNV_OFFSET;
    hash = mix_string(hash, &ty.name);
    hash = mix_u64(hash, u64::from(ty.size));
    hash = mix_u64(hash, u64::from(ty.alignment));
    hash = mix_u64(hash, u64::from(ty.flags.0));
    hash = mix_u64(hash, ty.base_id);
    hash = mix_string(hash, &ty.base_name);

    hash = mix_u64(hash, ty.fields.len() as u64);
    for field in &ty.fields {
        hash = mix_string(hash, &field.name);
        hash = mix_string(hash, &field.type_name);
        hash = mix_u64(hash, u64::from(field.abi_offset));
        hash = mix_u64(hash, u64::from(field.abi_size));
        hash = mix_u64(hash, u64::from(field.alignment));
        hash = mix_u64(hash, u64::from(field.element_count));
        hash = mix_u64(hash, u64::from(field.kind as u8));
        hash = mix_u64(hash, u64::from(field.flags.0));
        hash = mix_u64(hash, field.range_min.to_bits());
        hash = mix_u64(hash, field.range_max.to_bits());
    }

    hash = mix_u64(hash, ty.enumerators.len() as u64);
    for entry in &ty.enumerators {
        hash = mix_string(hash, &entry.name);
        hash = mix_u64(hash, entry.value as u64);
    }
    hash
}
