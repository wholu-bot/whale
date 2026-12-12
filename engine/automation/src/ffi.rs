//! C ABI bridge for the automation JSON codec.
//!
//! The C++ `Json::parse` / `Json::dump` and the strict-integer switch keep
//! their reference implementations in Json.cpp as the default path. When
//! `WHALE_AUTOMATION_RUST_BRIDGE` is enabled they delegate here:
//!   * parse decodes in Rust; the C++ side pulls the DOM back through the
//!     kind/accessor queries into its own `Json` values;
//!   * dump ingests the C++ `Json` through the builder entry points and
//!     serializes in Rust.
//!
//! Any bridge failure (including non-UTF-8 input, which the byte-oriented
//! C++ parser accepts inside strings) makes the C++ side fall back to the
//! reference implementation, so parity is never at the mercy of the ABI.
//!
//! Ownership: parse/builders return boxed handles freed by
//! `whale_automation_json_free`; child handles from `array_at` /
//! `object_value_at` are owned clones freed the same way. `append` /
//! `set_member` consume the value handle only on success. Strings returned
//! by dump/accessors are freed by `whale_automation_json_free_string`.
//! Every entry point is wrapped in `catch_unwind`.

#![allow(unsafe_code)]

use crate::{Json, strict_integer_validation_enabled};
use std::ffi::{CString, c_char, c_void};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::ptr;
use std::slice;

type Handle = *mut c_void;

fn json_ref(handle: *const c_void) -> Option<&'static Json> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: handles are only created by the parse/builders below and
    // freed by whale_automation_json_free; callers must not use a handle
    // after freeing it.
    Some(unsafe { &*(handle as *const Json) })
}

fn string_to_c(text: &str) -> *mut c_char {
    match CString::new(text) {
        Ok(value) => value.into_raw(),
        Err(_) => ptr::null_mut(),
    }
}

fn set_error(out_error: *mut *mut c_char, message: &str) {
    if !out_error.is_null() {
        // SAFETY: callers pass either null (checked) or a writable char**.
        unsafe { *out_error = string_to_c(message) };
    }
}

fn byte_slice<'a>(data: *const u8, len: usize) -> Option<&'a [u8]> {
    if len == 0 {
        return Some(&[]);
    }
    if data.is_null() || len > isize::MAX as usize {
        return None;
    }
    // SAFETY: the caller guarantees `len` readable bytes at `data`.
    Some(unsafe { slice::from_raw_parts(data, len) })
}

fn copy_bytes(bytes: &[u8], out: *mut u8, cap: usize) -> usize {
    if !out.is_null() && cap > 0 {
        let written = bytes.len().min(cap);
        // SAFETY: `out` is writable for `cap` bytes per the caller contract.
        unsafe { ptr::copy_nonoverlapping(bytes.as_ptr(), out, written) };
    }
    bytes.len()
}

// ---- parse / dump ------------------------------------------------------------

fn parse_impl(data: *const u8, len: usize, out_error: *mut *mut c_char) -> Handle {
    if !out_error.is_null() {
        // SAFETY: see set_error.
        unsafe { *out_error = ptr::null_mut() };
    }
    let Some(bytes) = byte_slice(data, len) else {
        set_error(out_error, "null JSON buffer");
        return ptr::null_mut();
    };
    let Ok(text) = std::str::from_utf8(bytes) else {
        set_error(out_error, "invalid UTF-8 in JSON input");
        return ptr::null_mut();
    };
    match Json::parse(text) {
        Ok(value) => Box::into_raw(Box::new(value)) as Handle,
        Err(message) => {
            set_error(out_error, &message);
            ptr::null_mut()
        }
    }
}

/// Parses one JSON document. Returns a handle (free with
/// `whale_automation_json_free`) or null with `*out_error` set.
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_parse(
    data: *const u8,
    len: usize,
    out_error: *mut *mut c_char,
) -> Handle {
    match catch_unwind(AssertUnwindSafe(|| parse_impl(data, len, out_error))) {
        Ok(handle) => handle,
        Err(_) => {
            set_error(out_error, "json bridge panicked during parse");
            ptr::null_mut()
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_free(handle: *mut c_void) {
    if !handle.is_null() {
        // SAFETY: see json_ref.
        let drop_json = AssertUnwindSafe(|| drop(unsafe { Box::from_raw(handle as *mut Json) }));
        let _ = catch_unwind(drop_json);
    }
}

fn free_string_impl(ptr: *mut c_char) {
    if !ptr.is_null() {
        // SAFETY: strings are only created by string_to_c above.
        drop(unsafe { CString::from_raw(ptr) });
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_free_string(ptr: *mut c_char) {
    let _ = catch_unwind(AssertUnwindSafe(|| free_string_impl(ptr)));
}

/// Serializes the handled value compactly. Returns a heap C string or null.
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_dump(handle: *const c_void) -> *mut c_char {
    catch_unwind(AssertUnwindSafe(|| match json_ref(handle) {
        Some(value) => string_to_c(&value.dump()),
        None => ptr::null_mut(),
    }))
    .unwrap_or(ptr::null_mut())
}

// ---- accessors ---------------------------------------------------------------

/// Kind tag mirroring C++ `Json::Type` order (Null=0, Bool=1, Number=2,
/// String=3, Array=4, Object=5); 255 for an invalid handle.
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_kind(handle: *const c_void) -> u8 {
    catch_unwind(AssertUnwindSafe(|| {
        json_ref(handle).map_or(255, |value| match value {
            Json::Null => 0,
            Json::Bool(_) => 1,
            Json::Integer(_) | Json::Float(_) => 2,
            Json::String(_) => 3,
            Json::Array(_) => 4,
            Json::Object(_) => 5,
        })
    }))
    .unwrap_or(255)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_as_bool(handle: *const c_void, fallback: bool) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        json_ref(handle).map_or(fallback, |value| value.as_bool(fallback))
    }))
    .unwrap_or(fallback)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_as_i64(handle: *const c_void, fallback: i64) -> i64 {
    catch_unwind(AssertUnwindSafe(|| {
        json_ref(handle).map_or(fallback, |value| value.as_i64(fallback))
    }))
    .unwrap_or(fallback)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_as_f64(handle: *const c_void, fallback: f64) -> f64 {
    catch_unwind(AssertUnwindSafe(|| {
        json_ref(handle).map_or(fallback, |value| value.as_number(fallback))
    }))
    .unwrap_or(fallback)
}

/// Byte length of the string value (0 for non-strings/invalid handles).
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_string_len(handle: *const c_void) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        json_ref(handle).map_or(0, |value| value.as_str().len())
    }))
    .unwrap_or(0)
}

/// Copies the string bytes (at most `cap`) and returns the full length.
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_string_copy(
    handle: *const c_void,
    out: *mut u8,
    cap: usize,
) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        json_ref(handle).map_or(0, |value| copy_bytes(value.as_str().as_bytes(), out, cap))
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_array_len(handle: *const c_void) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        json_ref(handle).map_or(0, |value| value.as_array().len())
    }))
    .unwrap_or(0)
}

/// Returns an owned clone of array element `index`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_array_at(handle: *const c_void, index: usize) -> Handle {
    catch_unwind(AssertUnwindSafe(|| {
        match json_ref(handle).and_then(|value| value.as_array().get(index)) {
            Some(child) => Box::into_raw(Box::new(child.clone())) as Handle,
            None => ptr::null_mut(),
        }
    }))
    .unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_object_len(handle: *const c_void) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        json_ref(handle).map_or(0, |value| value.as_object().len())
    }))
    .unwrap_or(0)
}

/// Byte length of object member `index`'s key (0 when absent/invalid).
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_object_key_len(
    handle: *const c_void,
    index: usize,
) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        json_ref(handle)
            .and_then(|value| value.as_object().get(index))
            .map_or(0, |(key, _)| key.len())
    }))
    .unwrap_or(0)
}

/// Copies object member `index`'s key bytes and returns the full length.
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_object_key_copy(
    handle: *const c_void,
    index: usize,
    out: *mut u8,
    cap: usize,
) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        json_ref(handle)
            .and_then(|value| value.as_object().get(index))
            .map_or(0, |(key, _)| copy_bytes(key.as_bytes(), out, cap))
    }))
    .unwrap_or(0)
}

/// Returns an owned clone of object member `index`'s value, or null.
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_object_value_at(
    handle: *const c_void,
    index: usize,
) -> Handle {
    catch_unwind(AssertUnwindSafe(|| {
        match json_ref(handle).and_then(|value| value.as_object().get(index)) {
            Some((_, child)) => Box::into_raw(Box::new(child.clone())) as Handle,
            None => ptr::null_mut(),
        }
    }))
    .unwrap_or(ptr::null_mut())
}

// ---- builders (ingest direction) ---------------------------------------------

fn boxed(value: Json) -> Handle {
    Box::into_raw(Box::new(value)) as Handle
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_create_null() -> Handle {
    catch_unwind(AssertUnwindSafe(|| boxed(Json::Null))).unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_create_bool(value: bool) -> Handle {
    catch_unwind(AssertUnwindSafe(|| boxed(Json::Bool(value)))).unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_create_i64(value: i64) -> Handle {
    catch_unwind(AssertUnwindSafe(|| boxed(Json::Integer(value)))).unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_create_f64(value: f64) -> Handle {
    catch_unwind(AssertUnwindSafe(|| boxed(Json::Float(value)))).unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_create_string(data: *const u8, len: usize) -> Handle {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(bytes) = byte_slice(data, len) else {
            return ptr::null_mut();
        };
        let Ok(text) = std::str::from_utf8(bytes) else {
            return ptr::null_mut();
        };
        boxed(Json::String(text.to_string()))
    }))
    .unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_create_array() -> Handle {
    catch_unwind(AssertUnwindSafe(|| boxed(Json::array()))).unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_create_object() -> Handle {
    catch_unwind(AssertUnwindSafe(|| boxed(Json::object()))).unwrap_or(ptr::null_mut())
}

fn json_mut_ref(handle: *mut c_void) -> Option<&'static mut Json> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: builders are only handed handles from create_* above.
    Some(unsafe { &mut *(handle as *mut Json) })
}

/// Appends `value` (consumed on success only) to the array `parent`.
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_append(parent: *mut c_void, value: *mut c_void) -> bool {
    fn append_impl(parent: *mut c_void, value: *mut c_void) -> bool {
        let (Some(parent), Some(value)) = (json_mut_ref(parent), json_mut_ref(value)) else {
            return false;
        };
        if !matches!(*parent, Json::Array(_)) {
            return false;
        }
        // SAFETY: consume the value handle exactly once, on success only.
        let owned = unsafe { Box::from_raw(value as *mut Json) };
        parent.push(*owned);
        true
    }

    catch_unwind(AssertUnwindSafe(|| append_impl(parent, value))).unwrap_or(false)
}

/// Sets member `key` on the object `parent` (consuming `value` on success
/// only). Non-UTF-8 keys are refused without consuming.
#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_json_set_member(
    parent: *mut c_void,
    key_data: *const u8,
    key_len: usize,
    value: *mut c_void,
) -> bool {
    fn set_member_impl(
        parent: *mut c_void,
        key_data: *const u8,
        key_len: usize,
        value: *mut c_void,
    ) -> bool {
        let (Some(parent), Some(value)) = (json_mut_ref(parent), json_mut_ref(value)) else {
            return false;
        };
        if !matches!(*parent, Json::Object(_)) {
            return false;
        }
        let Some(key_bytes) = byte_slice(key_data, key_len) else {
            return false;
        };
        let Ok(key) = std::str::from_utf8(key_bytes) else {
            return false;
        };
        // SAFETY: consume the value handle exactly once, on success only.
        let owned = unsafe { Box::from_raw(value as *mut Json) };
        parent.set(key.to_string(), *owned);
        true
    }

    catch_unwind(AssertUnwindSafe(|| {
        set_member_impl(parent, key_data, key_len, value)
    }))
    .unwrap_or(false)
}

// ---- strict integer validation switch -----------------------------------------

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_set_strict_integer_validation(enabled: bool) {
    crate::set_strict_integer_validation(enabled);
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_automation_strict_integer_validation_enabled() -> bool {
    strict_integer_validation_enabled()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse_ok(text: &str) -> Handle {
        let mut error: *mut c_char = ptr::null_mut();
        let handle = whale_automation_json_parse(text.as_ptr(), text.len(), &mut error);
        assert!(!handle.is_null(), "parse failed: {text}");
        assert!(error.is_null());
        handle
    }

    fn dump_of(handle: Handle) -> String {
        let ptr = whale_automation_json_dump(handle);
        assert!(!ptr.is_null());
        // SAFETY: dump returns a heap C string freed right after the copy.
        let text = unsafe { std::ffi::CStr::from_ptr(ptr) }
            .to_str()
            .unwrap()
            .to_string();
        whale_automation_json_free_string(ptr);
        text
    }

    #[test]
    fn parse_and_dump_round_trip_through_the_c_abi() {
        let text = "{\"a\":[1,true,\"x\"],\"b\":2.5}";
        let handle = parse_ok(text);
        assert_eq!(whale_automation_json_kind(handle), 5);
        assert_eq!(whale_automation_json_object_len(handle), 2);

        let mut key = [0u8; 8];
        assert_eq!(whale_automation_json_object_key_len(handle, 0), 1);
        assert_eq!(
            whale_automation_json_object_key_copy(handle, 0, key.as_mut_ptr(), key.len()),
            1
        );
        assert_eq!(&key[..1], b"a");

        let array = whale_automation_json_object_value_at(handle, 0);
        assert!(!array.is_null());
        assert_eq!(whale_automation_json_kind(array), 4);
        assert_eq!(whale_automation_json_array_len(array), 3);
        let first = whale_automation_json_array_at(array, 0);
        assert_eq!(whale_automation_json_as_i64(first, -1), 1);
        whale_automation_json_free(first);
        let second = whale_automation_json_array_at(array, 1);
        assert!(whale_automation_json_as_bool(second, false));
        whale_automation_json_free(second);
        let third = whale_automation_json_array_at(array, 2);
        let mut buf = [0u8; 8];
        assert_eq!(whale_automation_json_string_len(third), 1);
        assert_eq!(
            whale_automation_json_string_copy(third, buf.as_mut_ptr(), buf.len()),
            1
        );
        assert_eq!(&buf[..1], b"x");
        whale_automation_json_free(third);
        whale_automation_json_free(array);

        let number = whale_automation_json_object_value_at(handle, 1);
        assert_eq!(whale_automation_json_kind(number), 2);
        assert_eq!(whale_automation_json_as_f64(number, 0.0), 2.5);
        whale_automation_json_free(number);

        assert_eq!(dump_of(handle), text);
        whale_automation_json_free(handle);
    }

    #[test]
    fn builders_assemble_a_document() {
        let array = whale_automation_json_create_array();
        assert!(!array.is_null());
        let one = whale_automation_json_create_i64(1);
        assert!(whale_automation_json_append(array, one));
        let text_value = whale_automation_json_create_string(b"x".as_ptr(), 1);
        assert!(whale_automation_json_append(array, text_value));
        assert_eq!(dump_of(array), "[1,\"x\"]");

        let object = whale_automation_json_create_object();
        assert!(whale_automation_json_set_member(
            object,
            b"list".as_ptr(),
            4,
            array
        ));
        assert_eq!(dump_of(object), "{\"list\":[1,\"x\"]}");
        whale_automation_json_free(object);
    }

    #[test]
    fn parse_failures_report_errors() {
        let mut error: *mut c_char = ptr::null_mut();
        let handle = whale_automation_json_parse(b"{".as_ptr(), 1, &mut error);
        assert!(handle.is_null());
        assert!(!error.is_null());
        whale_automation_json_free_string(error);
        assert_eq!(whale_automation_json_kind(ptr::null()), 255);
        assert!(whale_automation_json_dump(ptr::null()).is_null());
    }

    #[test]
    fn strict_switch_round_trips() {
        whale_automation_set_strict_integer_validation(true);
        assert!(whale_automation_strict_integer_validation_enabled());
        whale_automation_set_strict_integer_validation(false);
        assert!(!whale_automation_strict_integer_validation_enabled());
    }
}
