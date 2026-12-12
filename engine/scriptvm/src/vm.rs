//! Stack VM interpreter. Ported from VM.cpp.

use crate::bytecode::verify_program;
use crate::host::{HostCallContext, HostRegistry};
use crate::types::*;

// ---- VM --------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RunStatus {
    Ok,
    RuntimeError,
    BudgetExceeded,
    CallDepthExceeded,
    EntryNotFound,
    ArgumentMismatch,
    HostNotFound,
    BadProgram,
}

#[derive(Clone, Copy, Debug)]
pub struct VmLimits {
    pub instruction_budget: u32,
    pub call_depth: u32,
    pub stack_values: u32,
}

impl Default for VmLimits {
    fn default() -> Self {
        Self {
            instruction_budget: 100_000,
            call_depth: 64,
            stack_values: 4096,
        }
    }
}

#[derive(Clone, Debug)]
pub struct RunResult {
    pub status: RunStatus,
    pub value: Value,
    pub instructions: u32,
    pub error: String,
}

impl Default for RunResult {
    fn default() -> Self {
        Self {
            status: RunStatus::BadProgram,
            value: Value::unit(),
            instructions: 0,
            error: String::new(),
        }
    }
}

impl RunResult {
    #[must_use]
    pub fn ok(&self) -> bool {
        self.status == RunStatus::Ok
    }
}

#[derive(Clone, Copy)]
struct Frame {
    function_index: u32,
    pc: u32,
    locals_base: u32,
    stack_base: u32,
}

struct Interpreter<'a> {
    program: &'a Program,
    hosts: &'a HostRegistry,
    limits: VmLimits,
    stack: Vec<Value>,
    locals: Vec<Value>,
    frames: Vec<Frame>,
    instructions: u32,
    done: bool,
    return_value: Value,
    status: RunStatus,
    error: String,
}

impl<'a> Interpreter<'a> {
    fn new(program: &'a Program, hosts: &'a HostRegistry, mut limits: VmLimits) -> Self {
        if limits.stack_values == 0 {
            limits.stack_values = 1;
        }
        if limits.call_depth == 0 {
            limits.call_depth = 1;
        }
        Self {
            program,
            hosts,
            limits,
            stack: Vec::new(),
            locals: Vec::new(),
            frames: Vec::new(),
            instructions: 0,
            done: false,
            return_value: Value::unit(),
            status: RunStatus::Ok,
            error: String::new(),
        }
    }

    fn fail(&mut self, function: &Function, pc: u32, message: impl Into<String>) -> bool {
        self.status = RunStatus::RuntimeError;
        self.error = format!("{}:{}: {}", function.name, pc, message.into());
        false
    }

    fn fail_host(&mut self, function: &Function, pc: u32, message: impl Into<String>) -> bool {
        self.status = RunStatus::HostNotFound;
        self.error = format!("{}:{}: {}", function.name, pc, message.into());
        false
    }

    fn push(&mut self, value: Value) -> bool {
        if self.stack.len() >= self.limits.stack_values as usize {
            self.status = RunStatus::RuntimeError;
            self.error = format!("value stack limit {} exceeded", self.limits.stack_values);
            return false;
        }
        self.stack.push(value);
        true
    }

    fn pop(&mut self, function: &Function, pc: u32) -> Option<Value> {
        self.stack.pop().or_else(|| {
            self.fail(function, pc, "value stack underflow");
            None
        })
    }

    fn prepare_frame(&mut self, function_index: u32, arguments: &[Value]) -> bool {
        let function = &self.program.functions[function_index as usize];
        let locals_base = self.locals.len();
        self.locals
            .resize(locals_base + function.local_types.len(), Value::unit());
        for (index, ty) in function.local_types.iter().enumerate() {
            self.locals[locals_base + index] = Value::default_for(*ty);
        }
        for (index, value) in arguments.iter().enumerate() {
            self.locals[locals_base + index] = *value;
        }
        let stack_base = self.stack.len();
        self.frames.push(Frame {
            function_index,
            pc: 0,
            locals_base: locals_base as u32,
            stack_base: stack_base as u32,
        });
        true
    }

    fn run(mut self, function_index: u32, arguments: &[Value]) -> RunResult {
        let function = &self.program.functions[function_index as usize];
        if arguments.len() != function.parameters.len() {
            return RunResult {
                status: RunStatus::ArgumentMismatch,
                error: format!(
                    "entry '{}' expects {} argument(s), found {}",
                    function.name,
                    function.parameters.len(),
                    arguments.len()
                ),
                ..RunResult::default()
            };
        }
        for (index, (value, expected)) in arguments.iter().zip(&function.parameters).enumerate() {
            if value.ty != *expected {
                return RunResult {
                    status: RunStatus::ArgumentMismatch,
                    error: format!(
                        "entry '{}' argument {} expects {}, found {}",
                        function.name,
                        index + 1,
                        expected.name(),
                        value.ty.name()
                    ),
                    ..RunResult::default()
                };
            }
        }
        self.prepare_frame(function_index, arguments);
        let mut instructions = 0u32;
        while let Some(frame) = self.frames.last().copied() {
            if self.done {
                break;
            }
            let function = &self.program.functions[frame.function_index as usize];
            if frame.pc as usize >= function.code.len() {
                self.fail(function, frame.pc, "function ran past the end of its code");
                break;
            }
            if instructions >= self.limits.instruction_budget {
                self.status = RunStatus::BudgetExceeded;
                self.error = format!(
                    "instruction budget {} exhausted",
                    self.limits.instruction_budget
                );
                break;
            }
            let instruction = function.code[frame.pc as usize];
            let pc = frame.pc;
            self.frames.last_mut().expect("frame is present").pc += 1;
            instructions += 1;
            if !self.execute(function, frame, instruction, pc) {
                break;
            }
        }
        self.instructions = instructions;
        RunResult {
            status: self.status,
            value: if self.done {
                self.return_value
            } else {
                Value::unit()
            },
            instructions,
            error: self.error,
        }
    }

    fn execute(
        &mut self,
        function: &Function,
        frame: Frame,
        instruction: Instruction,
        pc: u32,
    ) -> bool {
        match instruction.op {
            Op::Nop => true,
            Op::PushI32 => self.push(Value::i32(instruction.imm)),
            Op::PushF32 => self.push(Value::f32_bits(instruction.imm as u32)),
            Op::PushBool => self.push(Value::boolean(instruction.imm != 0)),
            Op::PushString => {
                if instruction.imm < 0
                    || instruction.imm as u32 >= self.program.strings.len() as u32
                {
                    self.fail(function, pc, "string index is out of range")
                } else {
                    self.push(Value::string(instruction.imm as u32))
                }
            }
            Op::PushUnit => self.push(Value::unit()),
            Op::LoadLocal => match self.local_slot(function, instruction, pc) {
                Some(slot) => self.push(self.locals[frame.locals_base as usize + slot]),
                None => false,
            },
            Op::StoreLocal => {
                let Some(slot) = self.local_slot(function, instruction, pc) else {
                    return false;
                };
                let Some(value) = self.pop(function, pc) else {
                    return false;
                };
                let expected = function.local_types[slot];
                if value.ty != expected {
                    return self.fail(
                        function,
                        pc,
                        format!(
                            "cannot store {} into local #{} of type {}",
                            value.ty.name(),
                            instruction.imm,
                            expected.name()
                        ),
                    );
                }
                self.locals[frame.locals_base as usize + slot] = value;
                true
            }
            Op::Pop => self.pop(function, pc).is_some(),
            Op::AddI32 | Op::SubI32 | Op::MulI32 | Op::DivI32 | Op::ModI32 => {
                self.binary_i32(function, pc, instruction.op)
            }
            Op::AddF32 | Op::SubF32 | Op::MulF32 | Op::DivF32 => {
                self.binary_f32(function, pc, instruction.op)
            }
            Op::NegI32 => {
                let Some(value) = self.pop(function, pc) else {
                    return false;
                };
                if value.ty != Type::I32 {
                    return self.fail(function, pc, "neg_i32 requires i32");
                }
                self.push(Value::i32(value.as_i32().wrapping_neg()))
            }
            Op::NegF32 => {
                let Some(value) = self.pop(function, pc) else {
                    return false;
                };
                if value.ty != Type::F32 {
                    return self.fail(function, pc, "neg_f32 requires f32");
                }
                self.push(Value::f32(-value.as_f32()))
            }
            Op::CmpEqI32
            | Op::CmpNeI32
            | Op::CmpLtI32
            | Op::CmpLeI32
            | Op::CmpGtI32
            | Op::CmpGeI32 => self.compare_i32(function, pc, instruction.op),
            Op::CmpEqF32
            | Op::CmpNeF32
            | Op::CmpLtF32
            | Op::CmpLeF32
            | Op::CmpGtF32
            | Op::CmpGeF32 => self.compare_f32(function, pc, instruction.op),
            Op::CmpEqBool | Op::CmpNeBool => self.compare_bool(function, pc, instruction.op),
            Op::CmpEqString
            | Op::CmpNeString
            | Op::CmpLtString
            | Op::CmpLeString
            | Op::CmpGtString
            | Op::CmpGeString => self.compare_string(function, pc, instruction.op),
            Op::Not => {
                let Some(value) = self.pop(function, pc) else {
                    return false;
                };
                if value.ty != Type::Bool {
                    return self.fail(function, pc, "not requires bool");
                }
                self.push(Value::boolean(!value.as_bool()))
            }
            Op::Jump => self.set_pc(function, frame, instruction.imm, pc),
            Op::JumpIfFalse | Op::JumpIfTrue => {
                let Some(value) = self.stack.last().copied() else {
                    return self.fail(function, pc, "value stack underflow");
                };
                if value.ty != Type::Bool {
                    return self.fail(function, pc, "conditional jump requires bool");
                }
                let jump = if instruction.op == Op::JumpIfTrue {
                    value.as_bool()
                } else {
                    !value.as_bool()
                };
                if jump {
                    self.set_pc(function, frame, instruction.imm, pc)
                } else {
                    true
                }
            }
            Op::Call => self.call(function, instruction, pc),
            Op::CallHost => self.call_host(function, instruction, pc),
            Op::Return => self.do_return(function, pc),
        }
    }

    fn local_slot(
        &mut self,
        function: &Function,
        instruction: Instruction,
        pc: u32,
    ) -> Option<usize> {
        if instruction.imm < 0 || instruction.imm as u32 >= function.local_types.len() as u32 {
            self.fail(function, pc, "local slot is out of range");
            None
        } else {
            Some(instruction.imm as usize)
        }
    }

    fn set_pc(&mut self, function: &Function, _frame: Frame, target: i32, pc: u32) -> bool {
        if target < 0 || target as u32 >= function.code.len() as u32 {
            return self.fail(function, pc, "jump target is out of range");
        }
        self.frames.last_mut().expect("frame is present").pc = target as u32;
        true
    }

    fn binary_i32(&mut self, function: &Function, pc: u32, op: Op) -> bool {
        let Some(right) = self.pop(function, pc) else {
            return false;
        };
        let Some(left) = self.pop(function, pc) else {
            return false;
        };
        if left.ty != Type::I32 || right.ty != Type::I32 {
            return self.fail(function, pc, "integer arithmetic requires two i32 values");
        }
        let lhs = left.as_i32() as u32;
        let rhs = right.as_i32() as u32;
        let value = match op {
            Op::AddI32 => lhs.wrapping_add(rhs),
            Op::SubI32 => lhs.wrapping_sub(rhs),
            Op::MulI32 => lhs.wrapping_mul(rhs),
            Op::DivI32 => {
                if right.as_i32() == 0 {
                    return self.fail(function, pc, "integer division by zero");
                }
                (i64::from(left.as_i32()) / i64::from(right.as_i32())) as u32
            }
            Op::ModI32 => {
                if right.as_i32() == 0 {
                    return self.fail(function, pc, "integer division by zero");
                }
                (i64::from(left.as_i32()) % i64::from(right.as_i32())) as u32
            }
            _ => return self.fail(function, pc, "unknown integer opcode"),
        };
        self.push(Value::i32(value as i32))
    }

    fn binary_f32(&mut self, function: &Function, pc: u32, op: Op) -> bool {
        let Some(right) = self.pop(function, pc) else {
            return false;
        };
        let Some(left) = self.pop(function, pc) else {
            return false;
        };
        if left.ty != Type::F32 || right.ty != Type::F32 {
            return self.fail(function, pc, "float arithmetic requires two f32 values");
        }
        let (lhs, rhs) = (left.as_f32(), right.as_f32());
        let value = match op {
            Op::AddF32 => lhs + rhs,
            Op::SubF32 => lhs - rhs,
            Op::MulF32 => lhs * rhs,
            Op::DivF32 => lhs / rhs,
            _ => return self.fail(function, pc, "unknown float opcode"),
        };
        self.push(Value::f32(value))
    }

    fn compare_i32(&mut self, function: &Function, pc: u32, op: Op) -> bool {
        let Some(right) = self.pop(function, pc) else {
            return false;
        };
        let Some(left) = self.pop(function, pc) else {
            return false;
        };
        if left.ty != Type::I32 || right.ty != Type::I32 {
            return self.fail(function, pc, "i32 comparison requires two i32 values");
        }
        let (lhs, rhs) = (left.as_i32(), right.as_i32());
        let result = match op {
            Op::CmpEqI32 => lhs == rhs,
            Op::CmpNeI32 => lhs != rhs,
            Op::CmpLtI32 => lhs < rhs,
            Op::CmpLeI32 => lhs <= rhs,
            Op::CmpGtI32 => lhs > rhs,
            Op::CmpGeI32 => lhs >= rhs,
            _ => false,
        };
        self.push(Value::boolean(result))
    }

    fn compare_f32(&mut self, function: &Function, pc: u32, op: Op) -> bool {
        let Some(right) = self.pop(function, pc) else {
            return false;
        };
        let Some(left) = self.pop(function, pc) else {
            return false;
        };
        if left.ty != Type::F32 || right.ty != Type::F32 {
            return self.fail(function, pc, "f32 comparison requires two f32 values");
        }
        let (lhs, rhs) = (left.as_f32(), right.as_f32());
        let result = match op {
            Op::CmpEqF32 => lhs == rhs,
            Op::CmpNeF32 => lhs != rhs,
            Op::CmpLtF32 => lhs < rhs,
            Op::CmpLeF32 => lhs <= rhs,
            Op::CmpGtF32 => lhs > rhs,
            Op::CmpGeF32 => lhs >= rhs,
            _ => false,
        };
        self.push(Value::boolean(result))
    }

    fn compare_bool(&mut self, function: &Function, pc: u32, op: Op) -> bool {
        let Some(right) = self.pop(function, pc) else {
            return false;
        };
        let Some(left) = self.pop(function, pc) else {
            return false;
        };
        if left.ty != Type::Bool || right.ty != Type::Bool {
            return self.fail(function, pc, "bool comparison requires two bool values");
        }
        let equal = left.as_bool() == right.as_bool();
        self.push(Value::boolean(if op == Op::CmpEqBool {
            equal
        } else {
            !equal
        }))
    }

    fn compare_string(&mut self, function: &Function, pc: u32, op: Op) -> bool {
        let Some(right) = self.pop(function, pc) else {
            return false;
        };
        let Some(left) = self.pop(function, pc) else {
            return false;
        };
        if left.ty != Type::String || right.ty != Type::String {
            return self.fail(function, pc, "string comparison requires two string values");
        }
        let (lhs_index, rhs_index) = (left.data as usize, right.data as usize);
        if lhs_index >= self.program.strings.len() || rhs_index >= self.program.strings.len() {
            return self.fail(function, pc, "string index is out of range");
        }
        let (lhs, rhs) = (
            &self.program.strings[lhs_index],
            &self.program.strings[rhs_index],
        );
        let result = match op {
            Op::CmpEqString => lhs == rhs,
            Op::CmpNeString => lhs != rhs,
            Op::CmpLtString => lhs < rhs,
            Op::CmpLeString => lhs <= rhs,
            Op::CmpGtString => lhs > rhs,
            Op::CmpGeString => lhs >= rhs,
            _ => false,
        };
        self.push(Value::boolean(result))
    }

    fn call(&mut self, function: &Function, instruction: Instruction, pc: u32) -> bool {
        if instruction.imm < 0 || instruction.imm as u32 >= self.program.functions.len() as u32 {
            return self.fail(function, pc, "call target is out of range");
        }
        let callee = &self.program.functions[instruction.imm as usize];
        if usize::from(instruction.b) != callee.parameters.len() {
            return self.fail(
                function,
                pc,
                format!(
                    "call to '{}' passes {} argument(s), expected {}",
                    callee.name,
                    instruction.b,
                    callee.parameters.len()
                ),
            );
        }
        if self.stack.len() < usize::from(instruction.b) {
            return self.fail(function, pc, "not enough values on the stack for the call");
        }
        let base = self.stack.len() - usize::from(instruction.b);
        for (index, parameter) in callee.parameters.iter().enumerate() {
            let value = self.stack[base + index];
            if value.ty != *parameter {
                return self.fail(
                    function,
                    pc,
                    format!(
                        "call to '{}' argument {} expects {}, found {}",
                        callee.name,
                        index + 1,
                        parameter.name(),
                        value.ty.name()
                    ),
                );
            }
        }
        if self.frames.len() >= self.limits.call_depth as usize {
            self.status = RunStatus::CallDepthExceeded;
            self.error = format!(
                "{}:{}: call depth limit {} exceeded",
                function.name, pc, self.limits.call_depth
            );
            return false;
        }
        let arguments = self.stack.split_off(base);
        self.prepare_frame(instruction.imm as u32, &arguments)
    }

    fn call_host(&mut self, function: &Function, instruction: Instruction, pc: u32) -> bool {
        if instruction.imm < 0 || instruction.imm as u32 >= self.program.strings.len() as u32 {
            return self.fail(function, pc, "host name index is out of range");
        }
        let name = self.program.strings[instruction.imm as usize].clone();
        let Some(host) = self.hosts.find(&name) else {
            return self.fail_host(
                function,
                pc,
                format!("host function '{name}' is not registered"),
            );
        };
        if usize::from(instruction.b) != host.parameters.len() {
            return self.fail(
                function,
                pc,
                format!(
                    "host '{name}' expects {} argument(s), found {}",
                    host.parameters.len(),
                    instruction.b
                ),
            );
        }
        if self.stack.len() < usize::from(instruction.b) {
            return self.fail(
                function,
                pc,
                "not enough values on the stack for the host call",
            );
        }
        let base = self.stack.len() - usize::from(instruction.b);
        for (index, parameter) in host.parameters.iter().enumerate() {
            let value = self.stack[base + index];
            if value.ty != *parameter {
                return self.fail(
                    function,
                    pc,
                    format!(
                        "host '{name}' argument {} expects {}, found {}",
                        index + 1,
                        parameter.name(),
                        value.ty.name()
                    ),
                );
            }
            if value.ty == Type::String && value.data as usize >= self.program.strings.len() {
                return self.fail(function, pc, "host string argument index is out of range");
            }
        }
        let arguments = self.stack[base..].to_vec();
        let generation = self.hosts.generation();
        let context = HostCallContext {
            strings: &self.program.strings,
        };
        let returned = match (host.callback)(&context, &arguments) {
            Ok(value) => value,
            Err(error) => return self.fail(function, pc, format!("host '{name}' failed: {error}")),
        };
        // A rebuild inside the callback cannot dangle: `host` is an owned clone.
        if self.hosts.generation() != generation {
            return self.fail(
                function,
                pc,
                "host registry rebuilt during host call; recompile and retry",
            );
        }
        if returned.ty != host.return_type {
            return self.fail(
                function,
                pc,
                format!(
                    "host '{name}' returned {}, expected {}",
                    returned.ty.name(),
                    host.return_type.name()
                ),
            );
        }
        if self.hosts.find(&name).is_none() {
            return self.fail_host(
                function,
                pc,
                format!("host function '{name}' is not registered"),
            );
        }
        self.stack.truncate(base);
        self.push(returned)
    }

    fn do_return(&mut self, function: &Function, pc: u32) -> bool {
        let Some(value) = self.pop(function, pc) else {
            return false;
        };
        if value.ty != function.return_type {
            return self.fail(
                function,
                pc,
                format!(
                    "function '{}' returns {}, expected {}",
                    function.name,
                    value.ty.name(),
                    function.return_type.name()
                ),
            );
        }
        let frame = self.frames.pop().expect("frame is present");
        self.stack.truncate(frame.stack_base as usize);
        self.locals.truncate(frame.locals_base as usize);
        if self.frames.is_empty() {
            self.return_value = value;
            self.done = true;
        } else {
            self.push(value);
        }
        true
    }
}

/// Runs one verified program entry. Verification is always performed here: the
/// C++ validated-input cache is an opt-in performance seam, not a behavior
/// contract, so no cache state is carried across runs.
#[must_use]
pub fn run_program(
    program: &Program,
    hosts: &HostRegistry,
    entry: &str,
    arguments: &[Value],
    limits: VmLimits,
) -> RunResult {
    if let Err(error) = verify_program(program) {
        return RunResult {
            status: RunStatus::BadProgram,
            error: format!("invalid program: {error}"),
            ..RunResult::default()
        };
    }
    let Some(index) = program.find(entry) else {
        return RunResult {
            status: RunStatus::EntryNotFound,
            error: format!("entry function '{entry}' not found"),
            ..RunResult::default()
        };
    };
    Interpreter::new(program, hosts, limits).run(index as u32, arguments)
}
