//! C ABI bridge for the ELNB codec and the verifier.
//!
//! The C++ entry points (in `Bytecode.cpp`) delegate to these functions
//! when `WHALE_SCRIPTVM_RUST_BRIDGE` is enabled:
//!   * `deserialize_program` decodes and verifies in Rust, then the C++ side
//!     pulls the plain data into its `Program` value through the accessors;
//!   * `verify_program` / `serialize_program` / `disassemble_program` take
//!     the other direction: the C++ side ingests its `Program` through
//!     `whale_scriptvm_program_*` builders, and Rust verifies, serializes or
//!     disassembles the ingested copy. Any
//!     ingest failure makes the C++ side fall back to its reference
//!     implementation, so bridge parity is never at the mercy of the ABI.
//!
//! Ownership follows the usual convention: handles and strings returned
//! here are freed by the matching `whale_scriptvm_free_*` functions. Handles
//! created by the builders are freed exactly like deserialized ones.
//!
//! Every entry point is wrapped in `catch_unwind`: a panic inside the
//! bridge becomes a null/false/zero result (or an error string for
//! `whale_scriptvm_deserialize`) instead of unwinding across the C boundary.
//!
//! Strings containing an interior NUL byte cannot cross this ABI (they are
//! returned as null); bytecode produced by the compiler never contains them
//! in practice, and the C++ side treats a null string as a hard error.

#![allow(unsafe_code)]

use crate::bytecode::{
    deserialize_program, disassemble_program, serialize_program, validation_input_hash,
    verify_program,
};
use crate::types::{Function, Instruction, Op, Program, Type};
use std::ffi::{CStr, CString, c_char, c_void};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::ptr;

fn program_ref(handle: *const c_void) -> Option<&'static Program> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: handles are only created by whale_scriptvm_deserialize and
    // freed by whale_scriptvm_free_program; callers must not free twice or
    // use a handle after freeing it. The boxed `Program` never moves while
    // the handle is live, so the reference stays valid for that span.
    Some(unsafe { &*(handle as *const Program) })
}

fn program_mut_ref(handle: *mut c_void) -> Option<&'static mut Program> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: same handle contract as program_ref; builders are only called
    // with handles from whale_scriptvm_program_create / _deserialize, and
    // never concurrently with readers on the C++ side.
    Some(unsafe { &mut *(handle as *mut Program) })
}

/// Reads `count` plain-data items from a caller-owned C array.
fn plain_slice<'a, T>(data: *const T, count: u32) -> Option<&'a [T]> {
    if count == 0 {
        return Some(&[]);
    }
    if data.is_null() || (count as usize) > isize::MAX as usize / core::mem::size_of::<T>() {
        return None;
    }
    // SAFETY: the caller guarantees `count` readable items at `data`.
    Some(unsafe { std::slice::from_raw_parts(data, count as usize) })
}

fn c_str_to_string(text: *const c_char) -> Option<String> {
    if text.is_null() {
        return None;
    }
    // SAFETY: the caller passes a valid NUL-terminated string.
    unsafe { CStr::from_ptr(text) }
        .to_str()
        .ok()
        .map(str::to_string)
}

/// One instruction as it crosses the ingest ABI. Mirrors the C++
// `Instruction` layout (8 bytes, append-only opcode numbering).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct WhaleScriptvmInstructionInput {
    pub op: u8,
    pub a: u8,
    pub b: u16,
    pub imm: i32,
}

/// Everything needed to ingest one function, grouped so the C entry point
/// stays a single pointer (and clippy stays quiet about argument counts).
#[repr(C)]
pub struct WhaleScriptvmFunctionInput {
    pub name: *const c_char,
    pub params: *const u8,
    pub param_count: u32,
    pub locals: *const u8,
    pub local_count: u32,
    pub return_type: u8,
    pub instructions: *const WhaleScriptvmInstructionInput,
    pub instruction_count: u32,
    pub lines: *const u32,
    pub line_count: u32,
}

fn types_from_raw(raw: &[u8]) -> Option<Vec<Type>> {
    raw.iter().map(|value| Type::from_raw(*value)).collect()
}

fn string_to_c(text: &str) -> *mut c_char {
    match CString::new(text) {
        Ok(value) => value.into_raw(),
        Err(_) => ptr::null_mut(),
    }
}

fn set_error(out_error: *mut *mut c_char, message: &str) {
    if !out_error.is_null() {
        // SAFETY: callers pass either null (checked above) or a writable
        // `char**` slot owned for the duration of the call.
        unsafe { *out_error = string_to_c(message) };
    }
}

fn deserialize_impl(data: *const u8, len: usize, out_error: *mut *mut c_char) -> *mut c_void {
    if !out_error.is_null() {
        // SAFETY: see set_error.
        unsafe { *out_error = ptr::null_mut() };
    }
    if data.is_null() && len > 0 {
        set_error(out_error, "null bytecode buffer");
        return ptr::null_mut();
    }
    if len > isize::MAX as usize {
        set_error(out_error, "bytecode buffer length is out of range");
        return ptr::null_mut();
    }
    // SAFETY: the caller guarantees `len` readable bytes at `data` (an empty
    // slice with a dangling pointer is fine, handled by the len==0 branch).
    let bytes: &[u8] = if len == 0 {
        &[]
    } else {
        unsafe { std::slice::from_raw_parts(data, len) }
    };
    match deserialize_program(bytes) {
        Ok(program) => Box::into_raw(Box::new(program)) as *mut c_void,
        Err(message) => {
            set_error(out_error, &message);
            ptr::null_mut()
        }
    }
}

/// Decodes and verifies one ELNB document. Returns an opaque program handle
/// on success (free with `whale_scriptvm_free_program`), or null with
/// `*out_error` set to a heap C string (free with `whale_scriptvm_free_string`).
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_deserialize(
    data: *const u8,
    len: usize,
    out_error: *mut *mut c_char,
) -> *mut c_void {
    match catch_unwind(AssertUnwindSafe(|| deserialize_impl(data, len, out_error))) {
        Ok(handle) => handle,
        Err(_) => {
            set_error(out_error, "bytecode bridge panicked during deserialization");
            ptr::null_mut()
        }
    }
}

// ---- ingest builders (C++ Program -> Rust Program) -------------------------

fn program_create_impl() -> *mut c_void {
    Box::into_raw(Box::new(Program::default())) as *mut c_void
}

/// Creates an empty program handle for ingest (free with
/// `whale_scriptvm_free_program`, like a deserialized handle).
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_program_create() -> *mut c_void {
    catch_unwind(AssertUnwindSafe(program_create_impl)).unwrap_or(ptr::null_mut())
}

fn push_string_impl(handle: *mut c_void, text: *const c_char) -> bool {
    let (Some(program), Some(text)) = (program_mut_ref(handle), c_str_to_string(text)) else {
        return false;
    };
    program.strings.push(text);
    true
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_program_push_string(
    handle: *mut c_void,
    text: *const c_char,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| push_string_impl(handle, text))).unwrap_or(false)
}

fn add_function_impl(handle: *mut c_void, input: *const WhaleScriptvmFunctionInput) -> bool {
    if input.is_null() {
        return false;
    }
    // SAFETY: the caller passes a valid input struct for the call duration.
    let input = unsafe { &*input };
    let (Some(program), Some(name)) = (program_mut_ref(handle), c_str_to_string(input.name)) else {
        return false;
    };
    let (Some(raw_params), Some(raw_locals), Some(raw_code), Some(raw_lines)) = (
        plain_slice(input.params, input.param_count),
        plain_slice(input.locals, input.local_count),
        plain_slice(input.instructions, input.instruction_count),
        plain_slice(input.lines, input.line_count),
    ) else {
        return false;
    };
    let (Some(parameters), Some(local_types), Some(return_type)) = (
        types_from_raw(raw_params),
        types_from_raw(raw_locals),
        Type::from_raw(input.return_type),
    ) else {
        return false;
    };
    let mut code = Vec::with_capacity(raw_code.len());
    for raw in raw_code {
        let Some(op) = Op::from_raw(raw.op) else {
            return false;
        };
        code.push(Instruction {
            op,
            a: raw.a,
            b: raw.b,
            imm: raw.imm,
        });
    }
    program.functions.push(Function {
        name,
        parameters,
        local_types,
        return_type,
        code,
        lines: raw_lines.to_vec(),
    });
    true
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_program_add_function(
    handle: *mut c_void,
    input: *const WhaleScriptvmFunctionInput,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| add_function_impl(handle, input))).unwrap_or(false)
}

// ---- serialize / verify over an ingested (or deserialized) program ---------

/// Byte size of the ELNB encoding of the handled program, or 0 when the
/// handle is invalid (a real encoding is never empty).
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_serialized_size(handle: *const c_void) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle).map_or(0, |p| serialize_program(p).len())
    }))
    .unwrap_or(0)
}

/// Writes the ELNB encoding into `out` (`cap` must be at least
/// `whale_scriptvm_serialized_size`). Returns false without writing when the
/// handle or buffer is invalid or too small.
fn serialize_into_impl(handle: *const c_void, out: *mut u8, cap: usize) -> bool {
    let Some(program) = program_ref(handle) else {
        return false;
    };
    let bytes = serialize_program(program);
    if out.is_null() || cap < bytes.len() {
        return false;
    }
    // SAFETY: `out` is writable for `cap` bytes per the caller contract,
    // and `cap >= bytes.len()` was just checked.
    unsafe { ptr::copy_nonoverlapping(bytes.as_ptr(), out, bytes.len()) };
    true
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_serialize_into(
    handle: *const c_void,
    out: *mut u8,
    cap: usize,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| serialize_into_impl(handle, out, cap))).unwrap_or(false)
}

fn verify_impl(handle: *const c_void, out_error: *mut *mut c_char) -> bool {
    if !out_error.is_null() {
        // SAFETY: see set_error.
        unsafe { *out_error = ptr::null_mut() };
    }
    match program_ref(handle) {
        Some(program) => match verify_program(program) {
            Ok(()) => true,
            Err(message) => {
                set_error(out_error, &message);
                false
            }
        },
        None => {
            set_error(out_error, "null program handle");
            false
        }
    }
}

/// Verifies the handled program. On failure returns false with `*out_error`
/// set to a heap C string (free with `whale_scriptvm_free_string`).
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_verify(
    handle: *const c_void,
    out_error: *mut *mut c_char,
) -> bool {
    match catch_unwind(AssertUnwindSafe(|| verify_impl(handle, out_error))) {
        Ok(valid) => valid,
        Err(_) => {
            set_error(out_error, "bytecode bridge panicked during verification");
            false
        }
    }
}

/// The validated-input hash of the handled program, or 0 for an invalid
/// handle (a real hash is the FNV offset basis at minimum, never 0 in
/// practice for these inputs).
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_validation_input_hash(handle: *const c_void) -> u64 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle).map_or(0, validation_input_hash)
    }))
    .unwrap_or(0)
}

/// Static type name for a raw tag, mirroring C++ `type_name` (including
/// `"?"` for out-of-range tags). Must NOT be freed, like `op_name` below.
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_type_name(raw: u8) -> *const c_char {
    let name: &CStr = match raw {
        0 => c"unit",
        1 => c"i32",
        2 => c"f32",
        3 => c"bool",
        4 => c"string",
        _ => c"?",
    };
    name.as_ptr()
}

/// Parses a type name back to its tag, or -1 when the name is unknown
/// (mirrors C++ `type_from_name`).
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_type_from_name(text: *const c_char) -> i32 {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(name) = c_str_to_string(text) else {
            return -1;
        };
        match name.as_str() {
            "unit" => Type::Unit as i32,
            "i32" => Type::I32 as i32,
            "f32" => Type::F32 as i32,
            "bool" => Type::Bool as i32,
            "string" => Type::String as i32,
            _ => -1,
        }
    }))
    .unwrap_or(-1)
}

/// Mirrors C++ `is_valid_type`: raw tags 0..=4 (`Unit`..=`String`).
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_is_valid_type(raw: u8) -> bool {
    Type::from_raw(raw).is_some()
}

/// Mirrors C++ `is_numeric`: only `I32` and `F32` are numeric.
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_is_numeric(raw: u8) -> bool {
    matches!(Type::from_raw(raw), Some(Type::I32 | Type::F32))
}

/// Static opcode name for a raw tag, mirroring C++ `op_name` (including
/// `"?"` for out-of-range tags). The returned pointer is to a string
/// literal and must NOT be freed.
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_op_name(raw: u8) -> *const c_char {
    let name: &CStr = match raw {
        0 => c"nop",
        1 => c"push_i32",
        2 => c"push_f32",
        3 => c"push_bool",
        4 => c"push_string",
        5 => c"push_unit",
        6 => c"load_local",
        7 => c"store_local",
        8 => c"pop",
        9 => c"add_i32",
        10 => c"sub_i32",
        11 => c"mul_i32",
        12 => c"div_i32",
        13 => c"mod_i32",
        14 => c"add_f32",
        15 => c"sub_f32",
        16 => c"mul_f32",
        17 => c"div_f32",
        18 => c"neg_i32",
        19 => c"neg_f32",
        20 => c"cmp_eq_i32",
        21 => c"cmp_ne_i32",
        22 => c"cmp_lt_i32",
        23 => c"cmp_le_i32",
        24 => c"cmp_gt_i32",
        25 => c"cmp_ge_i32",
        26 => c"cmp_eq_f32",
        27 => c"cmp_ne_f32",
        28 => c"cmp_lt_f32",
        29 => c"cmp_le_f32",
        30 => c"cmp_gt_f32",
        31 => c"cmp_ge_f32",
        32 => c"cmp_eq_bool",
        33 => c"cmp_ne_bool",
        34 => c"cmp_eq_string",
        35 => c"cmp_ne_string",
        36 => c"cmp_lt_string",
        37 => c"cmp_le_string",
        38 => c"cmp_gt_string",
        39 => c"cmp_ge_string",
        40 => c"not",
        41 => c"jump",
        42 => c"jump_if_false",
        43 => c"jump_if_true",
        44 => c"call",
        45 => c"call_host",
        46 => c"return",
        _ => c"?",
    };
    name.as_ptr()
}

/// Formats one value against the handled program's string pool (a null
/// handle means an empty pool). Returns a heap C string (free with
/// `whale_scriptvm_free_string`), or null for an invalid type tag — the
/// C++ reference renders those as `<invalid>`, so the wrapper falls back.
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_value_to_string(
    type_tag: u8,
    data: u32,
    handle: *const c_void,
) -> *mut c_char {
    catch_unwind(AssertUnwindSafe(|| match Type::from_raw(type_tag) {
        Some(ty) => {
            let strings: &[String] = program_ref(handle).map_or(&[], |p| p.strings.as_slice());
            let value = crate::types::Value { ty, data };
            string_to_c(&crate::types::value_to_string(&value, strings))
        }
        None => ptr::null_mut(),
    }))
    .unwrap_or(ptr::null_mut())
}

/// Disassembles the handled program into a heap C string (free with
/// `whale_scriptvm_free_string`), or null when the handle is invalid or the
/// text cannot cross the ABI (an interior NUL byte).
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_disassemble(handle: *const c_void) -> *mut c_char {
    catch_unwind(AssertUnwindSafe(|| match program_ref(handle) {
        Some(program) => string_to_c(&disassemble_program(program)),
        None => ptr::null_mut(),
    }))
    .unwrap_or(ptr::null_mut())
}

fn free_program_impl(handle: *mut c_void) {
    if !handle.is_null() {
        // SAFETY: see whale_scriptvm_deserialize.
        drop(unsafe { Box::from_raw(handle as *mut Program) });
    }
}

fn free_string_impl(ptr: *mut c_char) {
    if !ptr.is_null() {
        // SAFETY: strings are only created by string_to_c above.
        drop(unsafe { CString::from_raw(ptr) });
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_free_program(handle: *mut c_void) {
    let _ = catch_unwind(AssertUnwindSafe(|| free_program_impl(handle)));
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_free_string(ptr: *mut c_char) {
    let _ = catch_unwind(AssertUnwindSafe(|| free_string_impl(ptr)));
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_string_count(handle: *const c_void) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle).map_or(0, |p| p.strings.len() as u32)
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_string_at(handle: *const c_void, index: u32) -> *mut c_char {
    catch_unwind(AssertUnwindSafe(|| {
        match program_ref(handle).and_then(|p| p.strings.get(index as usize)) {
            Some(text) => string_to_c(text),
            None => ptr::null_mut(),
        }
    }))
    .unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_count(handle: *const c_void) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle).map_or(0, |p| p.functions.len() as u32)
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_name(handle: *const c_void, index: u32) -> *mut c_char {
    catch_unwind(AssertUnwindSafe(|| {
        match program_ref(handle).and_then(|p| p.functions.get(index as usize)) {
            Some(function) => string_to_c(&function.name),
            None => ptr::null_mut(),
        }
    }))
    .unwrap_or(ptr::null_mut())
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_return_type(handle: *const c_void, index: u32) -> u8 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle)
            .and_then(|p| p.functions.get(index as usize))
            .map_or(u8::MAX, |f| f.return_type as u8)
    }))
    .unwrap_or(u8::MAX)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_param_count(handle: *const c_void, index: u32) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle)
            .and_then(|p| p.functions.get(index as usize))
            .map_or(0, |f| f.parameters.len() as u32)
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_param_type(
    handle: *const c_void,
    index: u32,
    param: u32,
) -> u8 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle)
            .and_then(|p| p.functions.get(index as usize))
            .and_then(|f| f.parameters.get(param as usize))
            .map_or(u8::MAX, |ty| *ty as u8)
    }))
    .unwrap_or(u8::MAX)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_local_count(handle: *const c_void, index: u32) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle)
            .and_then(|p| p.functions.get(index as usize))
            .map_or(0, |f| f.local_types.len() as u32)
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_local_type(
    handle: *const c_void,
    index: u32,
    local: u32,
) -> u8 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle)
            .and_then(|p| p.functions.get(index as usize))
            .and_then(|f| f.local_types.get(local as usize))
            .map_or(u8::MAX, |ty| *ty as u8)
    }))
    .unwrap_or(u8::MAX)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_instruction_count(
    handle: *const c_void,
    index: u32,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle)
            .and_then(|p| p.functions.get(index as usize))
            .map_or(0, |f| f.code.len() as u32)
    }))
    .unwrap_or(0)
}

fn instruction_impl(
    handle: *const c_void,
    index: u32,
    pc: u32,
    out_op: *mut u8,
    out_a: *mut u8,
    out_b: *mut u16,
    out_imm: *mut i32,
) -> bool {
    let Some(instruction) = program_ref(handle)
        .and_then(|p| p.functions.get(index as usize))
        .and_then(|f| f.code.get(pc as usize))
    else {
        return false;
    };
    if out_op.is_null() || out_a.is_null() || out_b.is_null() || out_imm.is_null() {
        return false;
    }
    // SAFETY: the caller passes valid writable pointers for the out-params.
    unsafe {
        *out_op = instruction.op as u8;
        *out_a = instruction.a;
        *out_b = instruction.b;
        *out_imm = instruction.imm;
    }
    true
}

/// Writes one instruction through the out-pointers. Returns false without
/// touching them when the handle or indices are invalid.
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_instruction(
    handle: *const c_void,
    index: u32,
    pc: u32,
    out_op: *mut u8,
    out_a: *mut u8,
    out_b: *mut u16,
    out_imm: *mut i32,
) -> bool {
    catch_unwind(AssertUnwindSafe(|| {
        instruction_impl(handle, index, pc, out_op, out_a, out_b, out_imm)
    }))
    .unwrap_or(false)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_line_count(handle: *const c_void, index: u32) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle)
            .and_then(|p| p.functions.get(index as usize))
            .map_or(0, |f| f.lines.len() as u32)
    }))
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_function_line_at(
    handle: *const c_void,
    index: u32,
    pc: u32,
) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        program_ref(handle)
            .and_then(|p| p.functions.get(index as usize))
            .and_then(|f| f.lines.get(pc as usize))
            .copied()
            .unwrap_or(0)
    }))
    .unwrap_or(0)
}

/// Re-exported so C++ can sanity-check the Type tag numbering it mirrors.
#[unsafe(no_mangle)]
pub extern "C" fn whale_scriptvm_type_tag_count() -> u8 {
    catch_unwind(AssertUnwindSafe(|| Type::String as u8 + 1)).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bytecode::serialize_program;
    use crate::types::{Function, Instruction, Op};
    use std::ffi::CStr;

    fn sample_program() -> Program {
        Program {
            strings: vec![String::new(), "main".to_string()],
            functions: vec![Function {
                name: "main".to_string(),
                parameters: Vec::new(),
                local_types: vec![Type::Unit],
                return_type: Type::Unit,
                code: vec![
                    Instruction {
                        op: Op::PushI32,
                        a: 0,
                        b: 0,
                        imm: 42,
                    },
                    Instruction {
                        op: Op::Return,
                        a: 0,
                        b: 0,
                        imm: 0,
                    },
                ],
                lines: vec![7, 9],
            }],
        }
    }

    fn take_c_string(ptr: *mut c_char) -> String {
        assert!(!ptr.is_null());
        // SAFETY: strings come from string_to_c and are freed right after the
        // copy is made.
        let text = unsafe { CStr::from_ptr(ptr) }
            .to_str()
            .expect("bridge strings are UTF-8")
            .to_string();
        whale_scriptvm_free_string(ptr);
        text
    }

    #[test]
    fn round_trip_through_the_c_abi() {
        let bytes = serialize_program(&sample_program());
        let mut error: *mut c_char = ptr::null_mut();
        let handle = whale_scriptvm_deserialize(bytes.as_ptr(), bytes.len(), &mut error);
        assert!(!handle.is_null(), "deserialize failed");
        assert!(error.is_null());

        assert_eq!(whale_scriptvm_type_tag_count(), 5);
        assert_eq!(whale_scriptvm_string_count(handle), 2);
        assert_eq!(take_c_string(whale_scriptvm_string_at(handle, 1)), "main");
        assert_eq!(whale_scriptvm_function_count(handle), 1);
        assert_eq!(
            take_c_string(whale_scriptvm_function_name(handle, 0)),
            "main"
        );
        assert_eq!(whale_scriptvm_function_return_type(handle, 0), 0);
        assert_eq!(whale_scriptvm_function_param_count(handle, 0), 0);
        assert_eq!(whale_scriptvm_function_local_count(handle, 0), 1);
        assert_eq!(whale_scriptvm_function_local_type(handle, 0, 0), 0);
        assert_eq!(whale_scriptvm_function_instruction_count(handle, 0), 2);
        assert_eq!(whale_scriptvm_function_line_count(handle, 0), 2);
        assert_eq!(whale_scriptvm_function_line_at(handle, 0, 1), 9);

        let (mut op, mut a, mut b, mut imm) = (0u8, 0u8, 0u16, 0i32);
        assert!(whale_scriptvm_function_instruction(
            handle, 0, 0, &mut op, &mut a, &mut b, &mut imm
        ));
        assert_eq!((op, a, b, imm), (Op::PushI32 as u8, 0, 0, 42));
        assert!(whale_scriptvm_function_instruction(
            handle, 0, 1, &mut op, &mut a, &mut b, &mut imm
        ));
        assert_eq!(op, Op::Return as u8);
        assert!(!whale_scriptvm_function_instruction(
            handle, 0, 99, &mut op, &mut a, &mut b, &mut imm
        ));

        let expected_disassembly = concat!(
            "; Elan bytecode v1: 2 string(s), 1 function(s)\n",
            "fn main() -> unit locals=1\n",
            "     7  0000  push_i32      42\n",
            "     9  0001  return        \n",
            "\n",
        );
        assert_eq!(
            take_c_string(whale_scriptvm_disassemble(handle)),
            expected_disassembly
        );
        assert_eq!(
            whale_scriptvm_validation_input_hash(handle),
            validation_input_hash(&sample_program())
        );
        assert_ne!(whale_scriptvm_validation_input_hash(handle), 0);

        for raw in 0..=46u8 {
            // SAFETY: op_name always returns a static string literal.
            let text = unsafe { CStr::from_ptr(whale_scriptvm_op_name(raw)) }
                .to_str()
                .unwrap();
            assert_eq!(text, Op::from_raw(raw).unwrap().name(), "op {raw}");
        }
        for raw in [47u8, 255] {
            // SAFETY: same static-literal contract as above.
            let text = unsafe { CStr::from_ptr(whale_scriptvm_op_name(raw)) }
                .to_str()
                .unwrap();
            assert_eq!(text, "?", "op {raw}");
        }

        assert_eq!(
            take_c_string(whale_scriptvm_value_to_string(
                Type::String as u8,
                1,
                handle
            )),
            "\"main\""
        );
        assert_eq!(
            take_c_string(whale_scriptvm_value_to_string(
                Type::String as u8,
                99,
                handle
            )),
            "<string#99>"
        );
        assert_eq!(
            take_c_string(whale_scriptvm_value_to_string(
                Type::I32 as u8,
                (-7i32) as u32,
                ptr::null()
            )),
            "-7"
        );
        assert_eq!(
            take_c_string(whale_scriptvm_value_to_string(
                Type::F32 as u8,
                1.5f32.to_bits(),
                ptr::null()
            )),
            "1.5"
        );
        assert!(whale_scriptvm_value_to_string(99, 0, handle).is_null());

        whale_scriptvm_free_program(handle);
    }

    #[test]
    fn ingest_builder_serializes_and_verifies() {
        use std::ffi::CString;

        let handle = whale_scriptvm_program_create();
        assert!(!handle.is_null());
        let empty = CString::new("").unwrap();
        let main = CString::new("main").unwrap();
        assert!(whale_scriptvm_program_push_string(handle, empty.as_ptr()));
        assert!(whale_scriptvm_program_push_string(handle, main.as_ptr()));

        let locals: [u8; 1] = [Type::Unit as u8];
        let code = [
            WhaleScriptvmInstructionInput {
                op: Op::PushI32 as u8,
                a: 0,
                b: 0,
                imm: 42,
            },
            WhaleScriptvmInstructionInput {
                op: Op::Return as u8,
                a: 0,
                b: 0,
                imm: 0,
            },
        ];
        let lines: [u32; 2] = [7, 9];
        let input = WhaleScriptvmFunctionInput {
            name: main.as_ptr(),
            params: ptr::null(),
            param_count: 0,
            locals: locals.as_ptr(),
            local_count: 1,
            return_type: Type::Unit as u8,
            instructions: code.as_ptr(),
            instruction_count: code.len() as u32,
            lines: lines.as_ptr(),
            line_count: lines.len() as u32,
        };
        assert!(whale_scriptvm_program_add_function(handle, &input));

        let expected = serialize_program(&sample_program());
        assert_eq!(whale_scriptvm_serialized_size(handle), expected.len());
        let mut out = vec![0u8; expected.len()];
        assert!(whale_scriptvm_serialize_into(
            handle,
            out.as_mut_ptr(),
            out.len()
        ));
        assert_eq!(out, expected);

        let mut error: *mut c_char = ptr::null_mut();
        assert!(whale_scriptvm_verify(handle, &mut error));
        assert!(error.is_null());
        whale_scriptvm_free_program(handle);
    }

    #[test]
    fn ingest_rejects_bad_opcode_and_verify_reports_errors() {
        use std::ffi::CString;

        let handle = whale_scriptvm_program_create();
        assert!(!handle.is_null());
        let empty = CString::new("").unwrap();
        let main = CString::new("main").unwrap();
        assert!(whale_scriptvm_program_push_string(handle, empty.as_ptr()));
        assert!(whale_scriptvm_program_push_string(handle, main.as_ptr()));

        // Unknown opcode: ingest refuses the function outright.
        let locals: [u8; 1] = [Type::Unit as u8];
        let bad_code = [WhaleScriptvmInstructionInput {
            op: 99,
            a: 0,
            b: 0,
            imm: 0,
        }];
        let bad_lines: [u32; 1] = [1];
        let bad_input = WhaleScriptvmFunctionInput {
            name: main.as_ptr(),
            params: ptr::null(),
            param_count: 0,
            locals: locals.as_ptr(),
            local_count: 1,
            return_type: Type::Unit as u8,
            instructions: bad_code.as_ptr(),
            instruction_count: 1,
            lines: bad_lines.as_ptr(),
            line_count: 1,
        };
        assert!(!whale_scriptvm_program_add_function(handle, &bad_input));

        // No Return instruction: ingest accepts, verify rejects with a message.
        let code = [WhaleScriptvmInstructionInput {
            op: Op::PushUnit as u8,
            a: 0,
            b: 0,
            imm: 0,
        }];
        let input = WhaleScriptvmFunctionInput {
            instructions: code.as_ptr(),
            instruction_count: 1,
            ..bad_input
        };
        assert!(whale_scriptvm_program_add_function(handle, &input));
        let mut error: *mut c_char = ptr::null_mut();
        assert!(!whale_scriptvm_verify(handle, &mut error));
        assert!(!take_c_string(error).is_empty());
        whale_scriptvm_free_program(handle);
        assert_eq!(whale_scriptvm_serialized_size(ptr::null()), 0);
    }

    #[test]
    fn type_helpers_bridge() {
        for raw in 0..=4u8 {
            // SAFETY: type_name always returns a static string literal.
            let text = unsafe { CStr::from_ptr(whale_scriptvm_type_name(raw)) }
                .to_str()
                .unwrap();
            assert_eq!(text, Type::from_raw(raw).unwrap().name());
            assert!(whale_scriptvm_is_valid_type(raw));
        }
        // SAFETY: same static-literal contract as above.
        let text = unsafe { CStr::from_ptr(whale_scriptvm_type_name(99)) }
            .to_str()
            .unwrap();
        assert_eq!(text, "?");
        assert!(!whale_scriptvm_is_valid_type(99));

        assert!(whale_scriptvm_is_numeric(Type::I32 as u8));
        assert!(whale_scriptvm_is_numeric(Type::F32 as u8));
        assert!(!whale_scriptvm_is_numeric(Type::Unit as u8));
        assert!(!whale_scriptvm_is_numeric(99));

        use std::ffi::CString;
        for (name, tag) in [
            ("unit", Type::Unit as i32),
            ("i32", Type::I32 as i32),
            ("f32", Type::F32 as i32),
            ("bool", Type::Bool as i32),
            ("string", Type::String as i32),
        ] {
            let text = CString::new(name).unwrap();
            assert_eq!(whale_scriptvm_type_from_name(text.as_ptr()), tag);
        }
        let bogus = CString::new("bogus").unwrap();
        assert_eq!(whale_scriptvm_type_from_name(bogus.as_ptr()), -1);
        assert_eq!(whale_scriptvm_type_from_name(ptr::null()), -1);
    }

    #[test]
    fn truncated_input_reports_an_error_string() {
        let bytes = b"ELN";
        let mut error: *mut c_char = ptr::null_mut();
        let handle = whale_scriptvm_deserialize(bytes.as_ptr(), bytes.len(), &mut error);
        assert!(handle.is_null());
        assert_eq!(take_c_string(error), "truncated bytecode header");
    }

    #[test]
    fn null_handles_are_safe_defaults() {
        let null = ptr::null();
        assert_eq!(whale_scriptvm_string_count(null), 0);
        assert_eq!(whale_scriptvm_function_count(null), 0);
        assert!(whale_scriptvm_string_at(null, 0).is_null());
        assert!(whale_scriptvm_function_name(null, 0).is_null());
        assert!(whale_scriptvm_disassemble(null).is_null());
        assert_eq!(whale_scriptvm_validation_input_hash(null), 0);
        assert_eq!(whale_scriptvm_function_return_type(null, 0), u8::MAX);
        let (mut op, mut a, mut b, mut imm) = (0u8, 0u8, 0u16, 0i32);
        assert!(!whale_scriptvm_function_instruction(
            null, 0, 0, &mut op, &mut a, &mut b, &mut imm
        ));
        whale_scriptvm_free_program(ptr::null_mut());
        whale_scriptvm_free_string(ptr::null_mut());
    }
}
