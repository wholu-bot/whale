//! C ABI bridge for the reflection name helpers: type-name hashing and the
//! static `FieldKind` / `RegistrationError` name tables. The C++
//! implementations in Registry.cpp stay as the bridge-off path and as the
//! fallback for anything this module refuses (it refuses nothing: every
//! entry point is total, mirroring the C++ defaults of remapping a zero
//! hash to one and `"unknown"` for out-of-range enum tags).

#![allow(unsafe_code)]

use crate::layout::hash_type_name;
use std::ffi::{CStr, c_char};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::slice;

fn name_str(data: *const u8, len: usize) -> &'static str {
    if len == 0 || data.is_null() || len > isize::MAX as usize {
        return "";
    }
    // SAFETY: the caller guarantees `len` readable bytes at `data`.
    let bytes = unsafe { slice::from_raw_parts(data, len) };
    std::str::from_utf8(bytes).unwrap_or("")
}

/// FNV-1a type id for the name bytes (zero remapped to one, as in C++).
#[unsafe(no_mangle)]
pub extern "C" fn whale_reflection_hash_type_name(data: *const u8, len: usize) -> u64 {
    catch_unwind(AssertUnwindSafe(|| hash_type_name(name_str(data, len)))).unwrap_or(1)
}

fn static_name(table: &[&'static CStr], raw: u8) -> *const c_char {
    table
        .get(raw as usize)
        .map_or(c"unknown".as_ptr(), |name| name.as_ptr())
}

/// Static name for a raw `FieldKind` tag (`"unknown"` out of range).
/// The returned pointer is to a string literal and must NOT be freed.
#[unsafe(no_mangle)]
pub extern "C" fn whale_reflection_field_kind_name(raw: u8) -> *const c_char {
    static NAMES: [&CStr; 22] = [
        c"auto", c"bool", c"int8", c"int16", c"int32", c"int64", c"uint8", c"uint16", c"uint32",
        c"uint64", c"float", c"double", c"vec2", c"vec3", c"vec4", c"quat", c"mat4", c"string",
        c"entity", c"asset", c"enum", c"custom",
    ];
    static_name(&NAMES, raw)
}

/// Static name for a raw `RegistrationError` tag (`"unknown"` out of range).
#[unsafe(no_mangle)]
pub extern "C" fn whale_reflection_registration_error_name(raw: u8) -> *const c_char {
    static NAMES: [&CStr; 11] = [
        c"none",
        c"invalid-name",
        c"invalid-size",
        c"invalid-alignment",
        c"invalid-flags",
        c"invalid-field",
        c"duplicate-field",
        c"duplicate-type",
        c"type-id-collision",
        c"invalid-enum",
        c"invalid-range",
    ];
    static_name(&NAMES, raw)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{FieldKind, RegistrationError};

    fn text_of(ptr: *const c_char) -> String {
        assert!(!ptr.is_null());
        // SAFETY: names are static string literals.
        unsafe { CStr::from_ptr(ptr) }.to_str().unwrap().to_string()
    }

    #[test]
    fn name_tables_match_the_rust_enums() {
        for raw in 0..=21u8 {
            let kind = [
                FieldKind::Auto,
                FieldKind::Bool,
                FieldKind::Int8,
                FieldKind::Int16,
                FieldKind::Int32,
                FieldKind::Int64,
                FieldKind::UInt8,
                FieldKind::UInt16,
                FieldKind::UInt32,
                FieldKind::UInt64,
                FieldKind::Float,
                FieldKind::Double,
                FieldKind::Vec2,
                FieldKind::Vec3,
                FieldKind::Vec4,
                FieldKind::Quat,
                FieldKind::Mat4,
                FieldKind::String,
                FieldKind::Entity,
                FieldKind::Asset,
                FieldKind::Enum,
                FieldKind::Custom,
            ][raw as usize];
            assert_eq!(text_of(whale_reflection_field_kind_name(raw)), kind.name());
        }
        assert_eq!(text_of(whale_reflection_field_kind_name(99)), "unknown");

        for raw in 0..=10u8 {
            let error = [
                RegistrationError::None,
                RegistrationError::InvalidName,
                RegistrationError::InvalidSize,
                RegistrationError::InvalidAlignment,
                RegistrationError::InvalidFlags,
                RegistrationError::InvalidField,
                RegistrationError::DuplicateField,
                RegistrationError::DuplicateType,
                RegistrationError::TypeIdCollision,
                RegistrationError::InvalidEnum,
                RegistrationError::InvalidRange,
            ][raw as usize];
            assert_eq!(
                text_of(whale_reflection_registration_error_name(raw)),
                error.name()
            );
        }
        assert_eq!(
            text_of(whale_reflection_registration_error_name(99)),
            "unknown"
        );
    }

    #[test]
    fn hash_matches_layout_fn() {
        assert_eq!(
            whale_reflection_hash_type_name(b"Transform".as_ptr(), 9),
            hash_type_name("Transform")
        );
        assert_ne!(whale_reflection_hash_type_name(std::ptr::null(), 0), 0);
    }
}
