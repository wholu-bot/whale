//! Field access over a byte buffer holding one object. Ported from
//! `FieldAccess.h/.cpp`.
//!
//! The C++ helpers take `void* object` plus a `FieldInfo` (offset/size/kind)
//! and `memcpy` through the descriptor. Here the object is `&[u8]` /
//! `&mut [u8]` and every accessor re-checks kind, declared size and buffer
//! bounds before touching anything: a descriptor that disagrees with the
//! buffer can never read or write outside the member. String fields use the
//! same byte model: the region holds UTF-8 bytes NUL-padded to `field.size`.

use crate::layout::fixed_size_for_kind;
use crate::types::{FieldFlags, FieldInfo, FieldKind, Mat4, Quat, TypeInfo, Vec2, Vec3, Vec4};

#[must_use]
pub fn is_integer_kind(kind: FieldKind) -> bool {
    matches!(
        kind,
        FieldKind::Int8
            | FieldKind::Int16
            | FieldKind::Int32
            | FieldKind::Int64
            | FieldKind::UInt8
            | FieldKind::UInt16
            | FieldKind::UInt32
            | FieldKind::UInt64
    )
}

#[must_use]
pub fn is_signed_integer_kind(kind: FieldKind) -> bool {
    matches!(
        kind,
        FieldKind::Int8 | FieldKind::Int16 | FieldKind::Int32 | FieldKind::Int64
    )
}

#[must_use]
pub fn is_float_kind(kind: FieldKind) -> bool {
    matches!(kind, FieldKind::Float | FieldKind::Double)
}

fn kind_size_matches(field: &FieldInfo) -> bool {
    match field.kind {
        FieldKind::Enum => matches!(field.size, 1 | 2 | 4 | 8),
        FieldKind::Entity => field.size == 4,
        FieldKind::Asset => field.size == 8,
        _ => {
            let fixed = fixed_size_for_kind(field.kind);
            fixed != 0 && field.size == fixed
        }
    }
}

fn region<'a>(bytes: &'a [u8], field: &FieldInfo) -> Option<&'a [u8]> {
    let start = field.offset as usize;
    let end = start.checked_add(field.size as usize)?;
    bytes.get(start..end)
}

fn region_mut<'a>(bytes: &'a mut [u8], field: &FieldInfo) -> Option<&'a mut [u8]> {
    let start = field.offset as usize;
    let end = start.checked_add(field.size as usize)?;
    bytes.get_mut(start..end)
}

fn read_u64_le(slice: &[u8]) -> u64 {
    let mut value = 0u64;
    for (index, byte) in slice.iter().enumerate() {
        value |= u64::from(*byte) << (index * 8);
    }
    value
}

fn sign_extend(value: u64, bytes: usize) -> i64 {
    match bytes {
        1 => i8::from_le_bytes([value as u8]) as i64,
        2 => i16::from_le_bytes(value.to_le_bytes()[..2].try_into().unwrap()) as i64,
        4 => i32::from_le_bytes(value.to_le_bytes()[..4].try_into().unwrap()) as i64,
        _ => value as i64,
    }
}

fn write_le(slice: &mut [u8], value: u64) {
    for (index, byte) in slice.iter_mut().enumerate() {
        *byte = ((value >> (index * 8)) & 0xFF) as u8;
    }
}

#[must_use]
pub fn get_bool(bytes: &[u8], field: &FieldInfo) -> Option<bool> {
    if field.kind != FieldKind::Bool || field.size != 1 {
        return None;
    }
    Some(region(bytes, field)?[0] != 0)
}

pub fn set_bool(bytes: &mut [u8], field: &FieldInfo, value: bool) -> bool {
    if field.kind != FieldKind::Bool || field.size != 1 {
        return false;
    }
    let Some(slot) = region_mut(bytes, field) else {
        return false;
    };
    slot[0] = u8::from(value);
    true
}

#[must_use]
pub fn get_int(bytes: &[u8], field: &FieldInfo) -> Option<i64> {
    if !kind_size_matches(field) {
        return None;
    }
    let raw = region(bytes, field)?;
    let value = read_u64_le(raw);
    Some(match field.kind {
        FieldKind::Int8
        | FieldKind::Int16
        | FieldKind::Int32
        | FieldKind::Int64
        | FieldKind::Enum => sign_extend(value, field.size as usize),
        FieldKind::UInt8 | FieldKind::UInt16 | FieldKind::UInt32 | FieldKind::UInt64 => {
            value as i64
        }
        _ => return None,
    })
}

/// Rejects values that do not fit the member instead of truncating them;
/// a rejected call leaves the buffer untouched.
pub fn set_int(bytes: &mut [u8], field: &FieldInfo, value: i64) -> bool {
    if !kind_size_matches(field) {
        return false;
    }
    let signed_max = match field.kind {
        FieldKind::Int8 | FieldKind::Enum if field.size == 1 => i8::MAX as i64,
        FieldKind::Int16 | FieldKind::Enum if field.size == 2 => i16::MAX as i64,
        FieldKind::Int32 | FieldKind::Enum if field.size == 4 => i32::MAX as i64,
        FieldKind::Int64 | FieldKind::Enum if field.size == 8 => i64::MAX,
        FieldKind::UInt8 => u8::MAX as i64,
        FieldKind::UInt16 => u16::MAX as i64,
        FieldKind::UInt32 => u32::MAX as i64,
        FieldKind::UInt64 => i64::MAX, // a negative i64 never fits u64
        _ => return false,
    };
    let signed_min = match field.kind {
        FieldKind::Int8 | FieldKind::Enum if field.size == 1 => i8::MIN as i64,
        FieldKind::Int16 | FieldKind::Enum if field.size == 2 => i16::MIN as i64,
        FieldKind::Int32 | FieldKind::Enum if field.size == 4 => i32::MIN as i64,
        FieldKind::Int64 | FieldKind::Enum if field.size == 8 => i64::MIN,
        _ => 0,
    };
    if !(signed_min..=signed_max).contains(&value) {
        return false;
    }
    let Some(slot) = region_mut(bytes, field) else {
        return false;
    };
    write_le(slot, value as u64);
    true
}

#[must_use]
pub fn get_uint64(bytes: &[u8], field: &FieldInfo) -> Option<u64> {
    if !kind_size_matches(field) {
        return None;
    }
    let raw = region(bytes, field)?;
    let value = read_u64_le(raw);
    Some(match field.kind {
        FieldKind::Int8 | FieldKind::Int16 | FieldKind::Int32 | FieldKind::Int64 => {
            sign_extend(value, field.size as usize) as u64
        }
        FieldKind::UInt8
        | FieldKind::UInt16
        | FieldKind::UInt32
        | FieldKind::UInt64
        | FieldKind::Enum
        | FieldKind::Entity
        | FieldKind::Asset => value,
        _ => return None,
    })
}

pub fn set_uint64(bytes: &mut [u8], field: &FieldInfo, value: u64) -> bool {
    if !kind_size_matches(field) {
        return false;
    }
    let max = match field.kind {
        FieldKind::Int8 => i8::MAX as u64,
        FieldKind::Int16 => i16::MAX as u64,
        FieldKind::Int32 => i32::MAX as u64,
        FieldKind::Int64 => i64::MAX as u64,
        FieldKind::UInt8 | FieldKind::Enum if field.size == 1 => u8::MAX as u64,
        FieldKind::UInt16 | FieldKind::Enum if field.size == 2 => u16::MAX as u64,
        FieldKind::UInt32 | FieldKind::Enum if field.size == 4 => u32::MAX as u64,
        FieldKind::UInt64 | FieldKind::Enum if field.size == 8 => u64::MAX,
        FieldKind::Entity => u32::MAX as u64,
        FieldKind::Asset => u64::MAX,
        _ => return false,
    };
    if value > max {
        return false;
    }
    let Some(slot) = region_mut(bytes, field) else {
        return false;
    };
    write_le(slot, value);
    true
}

#[must_use]
pub fn get_float(bytes: &[u8], field: &FieldInfo) -> Option<f64> {
    let raw = region(bytes, field)?;
    match field.kind {
        FieldKind::Float if field.size == 4 => {
            Some(f64::from(f32::from_le_bytes(raw.try_into().ok()?)))
        }
        FieldKind::Double if field.size == 8 => Some(f64::from_le_bytes(raw.try_into().ok()?)),
        _ => None,
    }
}

pub fn set_float(bytes: &mut [u8], field: &FieldInfo, value: f64) -> bool {
    match field.kind {
        FieldKind::Float if field.size == 4 => {
            let converted = value as f32;
            if value.is_finite() && !converted.is_finite() {
                return false; // would saturate to infinity: report, don't corrupt
            }
            let Some(slot) = region_mut(bytes, field) else {
                return false;
            };
            slot.copy_from_slice(&converted.to_le_bytes());
            true
        }
        FieldKind::Double if field.size == 8 => {
            let Some(slot) = region_mut(bytes, field) else {
                return false;
            };
            slot.copy_from_slice(&value.to_le_bytes());
            true
        }
        _ => false,
    }
}

fn get_floats<const N: usize>(
    bytes: &[u8],
    field: &FieldInfo,
    kind: FieldKind,
) -> Option<[f32; N]> {
    if field.kind != kind || field.size as usize != N * 4 {
        return None;
    }
    let raw = region(bytes, field)?;
    let mut out = [0f32; N];
    for (index, chunk) in raw.chunks_exact(4).enumerate() {
        out[index] = f32::from_le_bytes(chunk.try_into().ok()?);
    }
    Some(out)
}

fn set_floats<const N: usize>(
    bytes: &mut [u8],
    field: &FieldInfo,
    kind: FieldKind,
    values: [f32; N],
) -> bool {
    if field.kind != kind || field.size as usize != N * 4 {
        return false;
    }
    let Some(slot) = region_mut(bytes, field) else {
        return false;
    };
    for (index, value) in values.iter().enumerate() {
        slot[index * 4..index * 4 + 4].copy_from_slice(&value.to_le_bytes());
    }
    true
}

#[must_use]
pub fn get_vec2(bytes: &[u8], field: &FieldInfo) -> Option<Vec2> {
    get_floats::<2>(bytes, field, FieldKind::Vec2).map(Vec2)
}
pub fn set_vec2(bytes: &mut [u8], field: &FieldInfo, value: Vec2) -> bool {
    set_floats(bytes, field, FieldKind::Vec2, value.0)
}
#[must_use]
pub fn get_vec3(bytes: &[u8], field: &FieldInfo) -> Option<Vec3> {
    get_floats::<3>(bytes, field, FieldKind::Vec3).map(Vec3)
}
pub fn set_vec3(bytes: &mut [u8], field: &FieldInfo, value: Vec3) -> bool {
    set_floats(bytes, field, FieldKind::Vec3, value.0)
}
#[must_use]
pub fn get_vec4(bytes: &[u8], field: &FieldInfo) -> Option<Vec4> {
    get_floats::<4>(bytes, field, FieldKind::Vec4).map(Vec4)
}
pub fn set_vec4(bytes: &mut [u8], field: &FieldInfo, value: Vec4) -> bool {
    set_floats(bytes, field, FieldKind::Vec4, value.0)
}
#[must_use]
pub fn get_quat(bytes: &[u8], field: &FieldInfo) -> Option<Quat> {
    get_floats::<4>(bytes, field, FieldKind::Quat).map(Quat)
}
pub fn set_quat(bytes: &mut [u8], field: &FieldInfo, value: Quat) -> bool {
    set_floats(bytes, field, FieldKind::Quat, value.0)
}
#[must_use]
pub fn get_mat4(bytes: &[u8], field: &FieldInfo) -> Option<Mat4> {
    get_floats::<16>(bytes, field, FieldKind::Mat4).map(Mat4)
}
pub fn set_mat4(bytes: &mut [u8], field: &FieldInfo, value: Mat4) -> bool {
    set_floats(bytes, field, FieldKind::Mat4, value.0)
}

/// Byte-model string field: UTF-8 bytes, NUL-padded to `field.size`.
#[must_use]
pub fn get_string(bytes: &[u8], field: &FieldInfo) -> Option<String> {
    if field.kind != FieldKind::String {
        return None;
    }
    let raw = region(bytes, field)?;
    let end = raw.iter().position(|byte| *byte == 0).unwrap_or(raw.len());
    std::str::from_utf8(&raw[..end]).ok().map(str::to_string)
}

pub fn set_string(bytes: &mut [u8], field: &FieldInfo, value: &str) -> bool {
    if field.kind != FieldKind::String || value.len() > field.size as usize {
        return false;
    }
    let Some(slot) = region_mut(bytes, field) else {
        return false;
    };
    slot.fill(0);
    slot[..value.len()].copy_from_slice(value.as_bytes());
    true
}

/// Visits fields in declaration order filtered by `required` (any-of semantics
/// inherited from the flag word has_field: `required` must be fully contained,
/// matching C++ `has_flag(field.flags, required)`). Returns fields visited;
/// a visitor returning false stops after counting that field.
pub fn visit_fields(
    ty: &TypeInfo,
    bytes: &[u8],
    required: FieldFlags,
    visitor: &mut dyn FnMut(&TypeInfo, &FieldInfo, &[u8]) -> bool,
) -> usize {
    let mut visited = 0;
    for field in &ty.fields {
        if !field.flags.contains(required) {
            continue;
        }
        let Some(raw) = region(bytes, field) else {
            continue;
        };
        visited += 1;
        if !visitor(ty, field, raw) {
            break;
        }
    }
    visited
}

pub fn visit_fields_mut(
    ty: &TypeInfo,
    bytes: &mut [u8],
    required: FieldFlags,
    visitor: &mut dyn FnMut(&TypeInfo, &FieldInfo, &mut [u8]) -> bool,
) -> usize {
    let mut visited = 0;
    for field in &ty.fields {
        if !field.flags.contains(required) {
            continue;
        }
        let Some(raw) = region_mut(bytes, field) else {
            continue;
        };
        visited += 1;
        if !visitor(ty, field, raw) {
            break;
        }
    }
    visited
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{Quat, Vec3};

    fn named_field(
        name: &str,
        kind: FieldKind,
        offset: u32,
        size: u32,
        flags: FieldFlags,
    ) -> FieldInfo {
        FieldInfo {
            name: name.to_string(),
            type_name: String::new(),
            offset,
            size,
            alignment: 4,
            abi_offset: offset,
            abi_size: size,
            element_count: 1,
            kind,
            flags,
            range_min: 0.0,
            range_max: 0.0,
        }
    }

    fn field(kind: FieldKind, offset: u32, size: u32) -> FieldInfo {
        named_field("value", kind, offset, size, FieldFlags::Serialize)
    }

    fn vec2_bits(value: &Vec2) -> [u32; 2] {
        value.0.map(f32::to_bits)
    }

    fn vec4_bits(value: &Vec4) -> [u32; 4] {
        value.0.map(f32::to_bits)
    }

    fn mat4_bits(value: &Mat4) -> [u32; 16] {
        value.0.map(f32::to_bits)
    }

    fn le_bytes<const N: usize>(values: [f32; N]) -> Vec<u8> {
        let mut out = Vec::with_capacity(N * 4);
        for value in values {
            out.extend_from_slice(&value.to_le_bytes());
        }
        out
    }

    #[test]
    fn predicates_cover_every_field_kind() {
        // Oracle mirrored from the C++ pin
        // (tests/unit/reflection/test_reflection.cpp,
        // reflection_kind_predicates_cover_every_field_kind): the eight
        // fixed-width integer kinds are integer, only the signed four are
        // signed, only Float/Double are float. Enum/Entity/Asset are NOT
        // integer kinds here even though some accessors accept them.
        let expectations: [(FieldKind, bool, bool, bool); 22] = [
            (FieldKind::Auto, false, false, false),
            (FieldKind::Bool, false, false, false),
            (FieldKind::Int8, true, true, false),
            (FieldKind::Int16, true, true, false),
            (FieldKind::Int32, true, true, false),
            (FieldKind::Int64, true, true, false),
            (FieldKind::UInt8, true, false, false),
            (FieldKind::UInt16, true, false, false),
            (FieldKind::UInt32, true, false, false),
            (FieldKind::UInt64, true, false, false),
            (FieldKind::Float, false, false, true),
            (FieldKind::Double, false, false, true),
            (FieldKind::Vec2, false, false, false),
            (FieldKind::Vec3, false, false, false),
            (FieldKind::Vec4, false, false, false),
            (FieldKind::Quat, false, false, false),
            (FieldKind::Mat4, false, false, false),
            (FieldKind::String, false, false, false),
            (FieldKind::Entity, false, false, false),
            (FieldKind::Asset, false, false, false),
            (FieldKind::Enum, false, false, false),
            (FieldKind::Custom, false, false, false),
        ];

        // The table must name every discriminant 0..=21 exactly once, so
        // a future variant cannot slip past this test unnoticed.
        let mut raws: Vec<u8> = expectations
            .iter()
            .map(|(kind, _, _, _)| *kind as u8)
            .collect();
        raws.sort_unstable();
        assert_eq!(raws, (0..=21u8).collect::<Vec<u8>>());

        for (kind, integer, signed, floating) in expectations {
            assert_eq!(is_integer_kind(kind), integer, "{kind:?}");
            assert_eq!(is_signed_integer_kind(kind), signed, "{kind:?}");
            assert_eq!(is_float_kind(kind), floating, "{kind:?}");
            // Signed kinds are a subset of integer kinds; float kinds are
            // disjoint from both (same invariant as the C++ u8-domain loop).
            assert!(!is_signed_integer_kind(kind) || is_integer_kind(kind));
            assert!(!(is_float_kind(kind) && is_integer_kind(kind)));
        }
    }

    #[test]
    fn predicates_out_of_domain_raw_values_have_no_kind() {
        // Divergence from the C++ pin, by construction: C++ can cast an
        // out-of-domain u8 (22, 100, 255, ...) to FieldKind and the
        // predicates answer false. Safe Rust cannot materialise an invalid
        // `FieldKind` at all (this crate denies unsafe code, and transmute
        // to an out-of-range discriminant would be UB), so the equivalent
        // contract is that the type itself closes the domain: every raw
        // value above Custom (21) has no FieldKind, and every value that
        // does have one satisfies the predicate invariants.
        fn kind_from_raw(raw: u8) -> Option<FieldKind> {
            Some(match raw {
                0 => FieldKind::Auto,
                1 => FieldKind::Bool,
                2 => FieldKind::Int8,
                3 => FieldKind::Int16,
                4 => FieldKind::Int32,
                5 => FieldKind::Int64,
                6 => FieldKind::UInt8,
                7 => FieldKind::UInt16,
                8 => FieldKind::UInt32,
                9 => FieldKind::UInt64,
                10 => FieldKind::Float,
                11 => FieldKind::Double,
                12 => FieldKind::Vec2,
                13 => FieldKind::Vec3,
                14 => FieldKind::Vec4,
                15 => FieldKind::Quat,
                16 => FieldKind::Mat4,
                17 => FieldKind::String,
                18 => FieldKind::Entity,
                19 => FieldKind::Asset,
                20 => FieldKind::Enum,
                21 => FieldKind::Custom,
                _ => return None,
            })
        }

        for raw in [22u8, 23, 100, 255] {
            assert_eq!(kind_from_raw(raw), None, "raw {raw}");
        }
        for raw in 0u16..=255 {
            match kind_from_raw(raw as u8) {
                Some(kind) => {
                    assert_eq!(kind as u16, raw);
                    assert!(!is_signed_integer_kind(kind) || is_integer_kind(kind));
                    assert!(!(is_float_kind(kind) && is_integer_kind(kind)));
                }
                None => assert!(raw > 21, "raw {raw} must map to a kind"),
            }
        }
    }

    #[test]
    fn vec2_set_get_round_trip_bit_exact() {
        let descriptor = field(FieldKind::Vec2, 8, 8);
        let mut bytes = vec![0xA5u8; 32];
        let expected = Vec2([-1.25, 3.5]);

        assert!(set_vec2(&mut bytes, &descriptor, expected));
        let got = get_vec2(&bytes, &descriptor).expect("vec2 at offset 8");
        assert_eq!(vec2_bits(&got), vec2_bits(&expected));
        assert_eq!(&bytes[8..16], le_bytes(expected.0).as_slice());
        assert!(bytes[..8].iter().all(|byte| *byte == 0xA5));
        assert!(bytes[16..].iter().all(|byte| *byte == 0xA5));

        // Zero overwrites cleanly in the other direction.
        assert!(set_vec2(&mut bytes, &descriptor, Vec2([0.0, 0.0])));
        assert_eq!(
            vec2_bits(&get_vec2(&bytes, &descriptor).unwrap()),
            [0.0f32.to_bits(), 0.0f32.to_bits()]
        );
    }

    #[test]
    fn vec4_set_get_round_trip_bit_exact() {
        let descriptor = field(FieldKind::Vec4, 16, 16);
        let mut bytes = vec![0x3Cu8; 64];
        let expected = Vec4([1.5, -2.25, 3.75, -4.125]);

        assert!(set_vec4(&mut bytes, &descriptor, expected));
        let got = get_vec4(&bytes, &descriptor).expect("vec4 at offset 16");
        assert_eq!(vec4_bits(&got), vec4_bits(&expected));
        assert_eq!(&bytes[16..32], le_bytes(expected.0).as_slice());
        assert!(bytes[..16].iter().all(|byte| *byte == 0x3C));
        assert!(bytes[32..].iter().all(|byte| *byte == 0x3C));
    }

    #[test]
    fn mat4_set_get_round_trip_bit_exact() {
        let descriptor = field(FieldKind::Mat4, 16, 64);
        let mut bytes = vec![0xC3u8; 96];
        // Sixteen distinct elements catch a transposed or off-by-one copy.
        let mut elements = [0f32; 16];
        for (index, element) in elements.iter_mut().enumerate() {
            *element = index as f32 * 0.5 - 3.0;
        }
        let expected = Mat4(elements);

        assert!(set_mat4(&mut bytes, &descriptor, expected));
        let got = get_mat4(&bytes, &descriptor).expect("mat4 at offset 16");
        assert_eq!(mat4_bits(&got), mat4_bits(&expected));
        assert_eq!(&bytes[16..80], le_bytes(expected.0).as_slice());
        assert!(bytes[..16].iter().all(|byte| *byte == 0xC3));
        assert!(bytes[80..].iter().all(|byte| *byte == 0xC3));
    }

    #[test]
    fn vec_mat_nonfinite_round_trip_bit_exact() {
        // Unlike set_float, the vec/mat setters never inspect the values:
        // NaN (including a payload), infinities, -0.0 and finite extremes
        // must survive bit-for-bit. Compare bits, never `==`, so NaN and
        // -0.0 are actually distinguished.
        let vec2_field = field(FieldKind::Vec2, 0, 8);
        let vec4_field = field(FieldKind::Vec4, 0, 16);
        let mat4_field = field(FieldKind::Mat4, 0, 64);

        let mut bytes = vec![0u8; 64];

        let vec2_cases = [
            Vec2([f32::NAN, f32::INFINITY]),
            Vec2([f32::from_bits(0x7fc0_0001), f32::NEG_INFINITY]),
            Vec2([f32::MAX, f32::MIN]),
            Vec2([-0.0, 0.0]),
        ];
        for expected in vec2_cases {
            assert!(set_vec2(&mut bytes, &vec2_field, expected));
            let got = get_vec2(&bytes, &vec2_field).unwrap();
            assert_eq!(vec2_bits(&got), vec2_bits(&expected));
            assert_eq!(&bytes[..8], le_bytes(expected.0).as_slice());
        }

        let vec4_cases = [
            Vec4([f32::NEG_INFINITY, f32::NAN, f32::INFINITY, -0.0]),
            Vec4([
                f32::from_bits(0xffc0_0002),
                f32::from_bits(0x7f80_0000),
                0.0,
                -0.0,
            ]),
        ];
        for expected in vec4_cases {
            assert!(set_vec4(&mut bytes, &vec4_field, expected));
            let got = get_vec4(&bytes, &vec4_field).unwrap();
            assert_eq!(vec4_bits(&got), vec4_bits(&expected));
        }
        // Semantic spot-checks per case shape: [-inf, NaN, +inf, -0.0],
        // then [negative NaN payload, +inf, +0.0, -0.0].
        let first = vec4_cases[0];
        assert!(set_vec4(&mut bytes, &vec4_field, first));
        let got = get_vec4(&bytes, &vec4_field).unwrap();
        assert!(got.0[0].is_infinite() && got.0[0].is_sign_negative());
        assert!(got.0[1].is_nan());
        assert!(got.0[2].is_infinite() && got.0[2].is_sign_positive());
        assert!(got.0[3].is_sign_negative() && got.0[3] == 0.0);
        let second = vec4_cases[1];
        assert!(set_vec4(&mut bytes, &vec4_field, second));
        let got = get_vec4(&bytes, &vec4_field).unwrap();
        assert!(got.0[0].is_nan() && got.0[0].is_sign_negative());
        assert!(got.0[1].is_infinite() && got.0[1].is_sign_positive());
        assert!(got.0[2] == 0.0 && !got.0[2].is_sign_negative());
        assert!(got.0[3].is_sign_negative() && got.0[3] == 0.0);

        let mut elements = [0f32; 16];
        elements[0] = f32::NAN;
        elements[5] = f32::NEG_INFINITY;
        elements[10] = -0.0;
        elements[15] = f32::INFINITY;
        let expected = Mat4(elements);
        assert!(set_mat4(&mut bytes, &mat4_field, expected));
        let got = get_mat4(&bytes, &mat4_field).unwrap();
        assert_eq!(mat4_bits(&got), mat4_bits(&expected));
        assert!(got.0[0].is_nan());
        assert!(got.0[5].is_infinite() && got.0[5].is_sign_negative());
        assert!(got.0[10].is_sign_negative() && got.0[10] == 0.0);
        assert!(got.0[15].is_infinite() && got.0[15].is_sign_positive());
    }

    #[test]
    fn vec_mat_accessors_reject_wrong_kind_and_buffer_unchanged() {
        // Same-size wrong kinds (Quat vs Vec4, both 16 bytes) isolate the
        // kind check from the size check. All descriptors lie inside the
        // buffer, so only the kind can be the reason for rejection.
        let vec2_field = field(FieldKind::Vec2, 0, 8);
        let vec3_field = field(FieldKind::Vec3, 8, 12);
        let vec4_field = field(FieldKind::Vec4, 20, 16);
        let quat_field = field(FieldKind::Quat, 36, 16);
        let mat4_field = field(FieldKind::Mat4, 52, 64);
        let int32_field = field(FieldKind::Int32, 116, 4);
        let float_field = field(FieldKind::Float, 120, 4);

        let mut bytes: Vec<u8> = (0..128u32).map(|index| index as u8).collect();
        let untouched = bytes.clone();

        assert_eq!(get_vec2(&bytes, &vec3_field), None);
        assert_eq!(get_vec2(&bytes, &vec4_field), None);
        assert_eq!(get_vec2(&bytes, &quat_field), None);
        assert_eq!(get_vec2(&bytes, &mat4_field), None);
        assert_eq!(get_vec2(&bytes, &int32_field), None);
        assert_eq!(get_vec2(&bytes, &float_field), None);
        assert_eq!(get_vec4(&bytes, &vec2_field), None);
        assert_eq!(get_vec4(&bytes, &quat_field), None);
        assert_eq!(get_vec4(&bytes, &mat4_field), None);
        assert_eq!(get_mat4(&bytes, &vec2_field), None);
        assert_eq!(get_mat4(&bytes, &vec4_field), None);
        assert_eq!(get_mat4(&bytes, &quat_field), None);

        assert!(!set_vec2(&mut bytes, &vec3_field, Vec2([1.0, 2.0])));
        assert!(!set_vec2(&mut bytes, &vec4_field, Vec2([1.0, 2.0])));
        assert!(!set_vec2(&mut bytes, &quat_field, Vec2([1.0, 2.0])));
        assert!(!set_vec2(&mut bytes, &mat4_field, Vec2([1.0, 2.0])));
        assert!(!set_vec4(
            &mut bytes,
            &vec2_field,
            Vec4([1.0, 2.0, 3.0, 4.0])
        ));
        assert!(!set_vec4(
            &mut bytes,
            &quat_field,
            Vec4([1.0, 2.0, 3.0, 4.0])
        ));
        assert!(!set_vec4(
            &mut bytes,
            &mat4_field,
            Vec4([1.0, 2.0, 3.0, 4.0])
        ));
        assert!(!set_mat4(&mut bytes, &vec2_field, Mat4([0.0; 16])));
        assert!(!set_mat4(&mut bytes, &vec4_field, Mat4([0.0; 16])));
        assert!(!set_mat4(&mut bytes, &quat_field, Mat4([0.0; 16])));

        assert_eq!(bytes, untouched);
    }

    #[test]
    fn vec_mat_accessors_reject_wrong_size_and_buffer_unchanged() {
        let mut bytes = vec![0xA5u8; 64];
        let untouched = bytes.clone();

        for size in [0u32, 4, 12, 16, 64] {
            let descriptor = field(FieldKind::Vec2, 0, size);
            assert_eq!(get_vec2(&bytes, &descriptor), None, "vec2 size {size}");
            assert!(
                !set_vec2(&mut bytes, &descriptor, Vec2([1.0, 2.0])),
                "vec2 size {size}"
            );
        }
        for size in [0u32, 8, 12, 20, 64] {
            let descriptor = field(FieldKind::Vec4, 0, size);
            assert_eq!(get_vec4(&bytes, &descriptor), None, "vec4 size {size}");
            assert!(
                !set_vec4(&mut bytes, &descriptor, Vec4([1.0, 2.0, 3.0, 4.0])),
                "vec4 size {size}"
            );
        }
        for size in [0u32, 16, 32, 63, 128] {
            let descriptor = field(FieldKind::Mat4, 0, size);
            assert_eq!(get_mat4(&bytes, &descriptor), None, "mat4 size {size}");
            assert!(
                !set_mat4(&mut bytes, &descriptor, Mat4([0.0; 16])),
                "mat4 size {size}"
            );
        }

        assert_eq!(bytes, untouched);
    }

    #[test]
    fn vec_mat_accessors_reject_out_of_bounds_and_buffer_unchanged() {
        let mut bytes = vec![0xA5u8; 64];
        let untouched = bytes.clone();

        // Correct kind and size, but the window starts past the end,
        // straddles the end, or has a maximal offset. Rust signature:
        // getters return None, setters return false.
        let cases: [(FieldKind, u32, u32); 9] = [
            (FieldKind::Vec2, 60, 8),
            (FieldKind::Vec2, 64, 8),
            (FieldKind::Vec2, 1000, 8),
            (FieldKind::Vec2, u32::MAX, 8),
            (FieldKind::Vec4, 56, 16),
            (FieldKind::Vec4, 64, 16),
            (FieldKind::Mat4, 8, 64),
            (FieldKind::Mat4, 16, 64),
            (FieldKind::Mat4, u32::MAX, 64),
        ];
        for (kind, offset, size) in cases {
            let descriptor = field(kind, offset, size);
            match kind {
                FieldKind::Vec2 => {
                    assert_eq!(get_vec2(&bytes, &descriptor), None, "{kind:?}@{offset}");
                    assert!(!set_vec2(&mut bytes, &descriptor, Vec2([1.0, 2.0])));
                }
                FieldKind::Vec4 => {
                    assert_eq!(get_vec4(&bytes, &descriptor), None, "{kind:?}@{offset}");
                    assert!(!set_vec4(
                        &mut bytes,
                        &descriptor,
                        Vec4([1.0, 2.0, 3.0, 4.0])
                    ));
                }
                _ => {
                    assert_eq!(get_mat4(&bytes, &descriptor), None, "{kind:?}@{offset}");
                    assert!(!set_mat4(&mut bytes, &descriptor, Mat4([0.0; 16])));
                }
            }
        }
        assert_eq!(bytes, untouched);

        // An empty buffer rejects even a well-formed descriptor at 0.
        let mut empty: Vec<u8> = Vec::new();
        let descriptor = field(FieldKind::Vec2, 0, 8);
        assert_eq!(get_vec2(&empty, &descriptor), None);
        assert!(!set_vec2(&mut empty, &descriptor, Vec2([1.0, 2.0])));

        // Positive control at the exact end boundary: 56 + 8 == len fits.
        let descriptor = field(FieldKind::Vec2, 56, 8);
        assert!(set_vec2(&mut bytes, &descriptor, Vec2([6.5, -7.5])));
        assert_eq!(
            vec2_bits(&get_vec2(&bytes, &descriptor).unwrap()),
            vec2_bits(&Vec2([6.5, -7.5]))
        );
        assert!(bytes[..56].iter().all(|byte| *byte == 0xA5));
    }

    #[test]
    fn visit_fields_mut_mutates_filters_skips_oob_and_stops_early() {
        let ty = TypeInfo {
            name: "VisitMutFixture".to_string(),
            fields: vec![
                named_field("a_vec2", FieldKind::Vec2, 0, 8, FieldFlags::Serialize),
                named_field(
                    "b_int",
                    FieldKind::Int32,
                    8,
                    4,
                    FieldFlags::Serialize | FieldFlags::Editor,
                ),
                named_field("c_float", FieldKind::Float, 12, 4, FieldFlags::Editor),
                named_field("d_vec2", FieldKind::Vec2, 16, 8, FieldFlags::None),
                named_field("oob", FieldKind::Vec2, 100, 8, FieldFlags::Serialize),
            ],
            ..Default::default()
        };

        // No flag filter: every in-bounds field in declaration order, the
        // out-of-bounds field skipped (not counted, visitor never sees it).
        let mut bytes = vec![0u8; 32];
        let mut names: Vec<String> = Vec::new();
        let visited = visit_fields_mut(
            &ty,
            &mut bytes,
            FieldFlags::None,
            &mut |ty, field, raw| {
                assert_eq!(ty.name, "VisitMutFixture");
                assert_eq!(raw.len(), field.size as usize);
                names.push(field.name.clone());
                raw.fill(0x11);
                true
            },
        );
        assert_eq!(visited, 4);
        assert_eq!(names, ["a_vec2", "b_int", "c_float", "d_vec2"]);
        assert!(bytes[..24].iter().all(|byte| *byte == 0x11));
        assert!(bytes[24..].iter().all(|byte| *byte == 0));

        // Serialize filter: a and b only (oob is Serialize but skipped).
        let mut bytes = vec![0u8; 32];
        let mut names: Vec<String> = Vec::new();
        let visited = visit_fields_mut(
            &ty,
            &mut bytes,
            FieldFlags::Serialize,
            &mut |_, field, raw| {
                names.push(field.name.clone());
                raw.fill(0x22);
                true
            },
        );
        assert_eq!(visited, 2);
        assert_eq!(names, ["a_vec2", "b_int"]);
        assert!(bytes[..12].iter().all(|byte| *byte == 0x22));
        assert!(bytes[12..].iter().all(|byte| *byte == 0));

        // Serialize|Editor requires both bits fully contained: only b.
        let mut bytes = vec![0u8; 32];
        let mut names: Vec<String> = Vec::new();
        let visited = visit_fields_mut(
            &ty,
            &mut bytes,
            FieldFlags::Serialize | FieldFlags::Editor,
            &mut |_, field, raw| {
                names.push(field.name.clone());
                raw.fill(0x44);
                true
            },
        );
        assert_eq!(visited, 1);
        assert_eq!(names, ["b_int"]);
        assert!(bytes[..8].iter().all(|byte| *byte == 0));
        assert!(bytes[8..12].iter().all(|byte| *byte == 0x44));
        assert!(bytes[12..].iter().all(|byte| *byte == 0));

        // Early stop: a visitor returning false stops after counting that
        // field; later fields are neither visited nor mutated.
        let mut bytes = vec![0u8; 32];
        let mut names: Vec<String> = Vec::new();
        let visited = visit_fields_mut(
            &ty,
            &mut bytes,
            FieldFlags::None,
            &mut |_, field, raw| {
                names.push(field.name.clone());
                raw.fill(0x33);
                false
            },
        );
        assert_eq!(visited, 1);
        assert_eq!(names, ["a_vec2"]);
        assert!(bytes[..8].iter().all(|byte| *byte == 0x33));
        assert!(bytes[8..].iter().all(|byte| *byte == 0));

        // Vec3/Quat accessors share the same get_floats/set_floats path;
        // pin them here so the wrong-kind descriptors above are known-good.
        let mut bytes = vec![0u8; 32];
        let vec3_field = field(FieldKind::Vec3, 0, 12);
        let quat_field = field(FieldKind::Quat, 16, 16);
        assert!(set_vec3(
            &mut bytes,
            &vec3_field,
            Vec3([-0.0, f32::NAN, f32::INFINITY])
        ));
        let got3 = get_vec3(&bytes, &vec3_field).unwrap();
        assert_eq!(
            got3.0.map(f32::to_bits),
            [(-0.0f32).to_bits(), f32::NAN.to_bits(), f32::INFINITY.to_bits()]
        );
        assert!(set_quat(
            &mut bytes,
            &quat_field,
            Quat([0.25, -0.5, 0.75, -1.0])
        ));
        assert_eq!(
            get_quat(&bytes, &quat_field).unwrap().0,
            [0.25f32, -0.5, 0.75, -1.0]
        );
    }
}
