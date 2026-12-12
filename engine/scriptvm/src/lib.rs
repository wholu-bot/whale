//! Whale Elan script VM port. Modules are split to mirror the buffer
//! boundaries of the C++ sources so each piece can be maintained on its own:
//! `types` (values/opcodes), `bytecode` (verify + ELNB codec), `host`
//! (registry), `vm` (interpreter), `ffi` (the C ABI bridge the engine links
//! through the opt-in staticlib). No C++ glue is inlined here.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]

pub mod bytecode;
pub mod ffi;
pub mod host;
pub mod types;
pub mod vm;

pub use bytecode::{
    deserialize_program, disassemble_program, serialize_program, validation_input_hash,
    verify_program,
};
pub use host::{HostCallContext, HostFunction, HostRegistry};
pub use types::{
    Function, Instruction, Op, Program, Type, Value, kFormatVersion, kMaxFunctions,
    kMaxInstructions, kMaxLocals, kMaxParameters, kMaxStringBytes, kMaxStrings, value_to_string,
};
pub use vm::{RunResult, RunStatus, VmLimits, run_program};

#[cfg(test)]
mod tests;
