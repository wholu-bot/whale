//! Whale reflection port, split by concern:
//! `types` (metadata), `layout` (hashing/ABI layout), `registry`
//! (validation + store + rebind), `builder` (TypeBuilder), `access`
//! (byte-buffer field access). No C++ glue is inlined here.

#![deny(unsafe_code)]
// Flag/kind names mirror the C++ Reflection.h vocabulary on purpose.
#![allow(non_upper_case_globals)]

pub mod access;
pub mod builder;
pub mod ffi;
pub mod layout;
pub mod registry;
pub mod types;

pub use access::{
    get_bool, get_float, get_int, get_mat4, get_quat, get_string, get_uint64, get_vec2, get_vec3,
    get_vec4, is_float_kind, is_integer_kind, is_signed_integer_kind, set_bool, set_float, set_int,
    set_mat4, set_quat, set_string, set_uint64, set_vec2, set_vec3, set_vec4, visit_fields,
    visit_fields_mut,
};
pub use builder::{FieldKindOf, FieldOptions, TypeBuilder, make_field_info};
pub use layout::{assign_abi_layout, compute_schema_hash, fixed_size_for_kind, hash_type_name};
pub use registry::{Registry, registry};
pub use types::{
    EnumEntry, FieldFlags, FieldInfo, FieldKind, Mat4, Quat, RegistrationError, RegistrationResult,
    TYPE_CATEGORY_MASK, TypeFlags, TypeId, TypeInfo, Vec2, Vec3, Vec4, kInvalidTypeId,
};

#[cfg(test)]
mod tests;
