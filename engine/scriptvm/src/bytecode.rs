//! Verification and ELNB serialization. Ported from Bytecode.cpp.

use crate::types::*;

// ---- verification ----------------------------------------------------------

fn verify_function(program: &Program, function: &Function) -> Result<(), String> {
    let fail = |message: String| Err(format!("function '{}' {}", function.name, message));
    if function.name.is_empty() {
        return Err("function with an empty name".to_string());
    }
    if function.parameters.len() > kMaxParameters as usize {
        return fail("has too many parameters".to_string());
    }
    if function.local_types.len() > kMaxLocals as usize {
        return fail("has too many locals".to_string());
    }
    if function.local_types.len() < function.parameters.len() {
        return fail("local table is shorter than its parameter list".to_string());
    }
    for (index, parameter) in function.parameters.iter().enumerate() {
        if function.local_types[index] != *parameter {
            return fail(format!("parameter {index} does not match its local type"));
        }
    }
    if function.code.is_empty() {
        return fail("has no instructions".to_string());
    }
    if function.code.len() > kMaxInstructions as usize {
        return fail("has too many instructions".to_string());
    }
    if function.lines.len() != function.code.len() {
        return fail("line table size does not match its code".to_string());
    }
    let mut has_return = false;
    for (pc, instruction) in function.code.iter().enumerate() {
        let local = |name: &str| -> Result<(), String> {
            if instruction.imm < 0 || instruction.imm as u32 >= function.local_types.len() as u32 {
                Err(format!(
                    "function '{}' pc {} {} local {} is out of range",
                    function.name, pc, name, instruction.imm
                ))
            } else {
                Ok(())
            }
        };
        let jump = || -> Result<(), String> {
            if instruction.imm < 0 || instruction.imm as u32 >= function.code.len() as u32 {
                Err(format!(
                    "function '{}' pc {} jump target {} is out of range",
                    function.name, pc, instruction.imm
                ))
            } else {
                Ok(())
            }
        };
        let string = |name: &str| -> Result<(), String> {
            if instruction.imm < 0 || instruction.imm as u32 >= program.strings.len() as u32 {
                Err(format!(
                    "function '{}' pc {} {} string {} is out of range",
                    function.name, pc, name, instruction.imm
                ))
            } else {
                Ok(())
            }
        };
        match instruction.op {
            Op::LoadLocal | Op::StoreLocal => local("local operand")?,
            Op::PushString | Op::CallHost => string("string operand")?,
            Op::Jump | Op::JumpIfFalse | Op::JumpIfTrue => jump()?,
            Op::Call => {
                if instruction.imm < 0 || instruction.imm as u32 >= program.functions.len() as u32 {
                    return Err(format!(
                        "function '{}' pc {} call target {} is out of range",
                        function.name, pc, instruction.imm
                    ));
                }
                let callee = &program.functions[instruction.imm as usize];
                if usize::from(instruction.b) != callee.parameters.len() {
                    return Err(format!(
                        "function '{}' pc {} calls '{}' with {} argument(s), expected {}",
                        function.name,
                        pc,
                        callee.name,
                        instruction.b,
                        callee.parameters.len()
                    ));
                }
            }
            Op::Return => has_return = true,
            _ => {}
        }
    }
    if !has_return {
        return fail("has no return instruction".to_string());
    }
    Ok(())
}

pub fn verify_program(program: &Program) -> Result<(), String> {
    if program.functions.is_empty() {
        return Err("program has no functions".to_string());
    }
    if program.strings.is_empty() {
        return Err("program string pool is empty".to_string());
    }
    if !program.strings[0].is_empty() {
        return Err("program string pool index 0 must be the empty string".to_string());
    }
    if program
        .strings
        .iter()
        .any(|text| text.len() > kMaxStringBytes as usize)
    {
        return Err("program contains a string longer than the limit".to_string());
    }
    let mut names = std::collections::HashSet::new();
    for function in &program.functions {
        if !names.insert(function.name.as_str()) {
            return Err(format!("duplicate function '{}'", function.name));
        }
        if !program.strings.iter().any(|text| text == &function.name) {
            return Err(format!(
                "function '{}' is missing from the string pool",
                function.name
            ));
        }
        verify_function(program, function)?;
    }
    Ok(())
}

/// Hash of exactly the bytes `verify_program` inspects, mirroring the C++
/// `validation_input_hash`: FNV-1a 64-bit mixing over sizes and contents,
/// deliberately excluding the line *values* and return types.
#[must_use]
pub fn validation_input_hash(program: &Program) -> u64 {
    const OFFSET: u64 = 14_695_981_039_346_656_037;
    const PRIME: u64 = 1_099_511_628_211;
    fn mix(hash: &mut u64, value: u64) {
        *hash ^= value;
        *hash = hash.wrapping_mul(PRIME);
    }
    fn mix_bytes(hash: &mut u64, bytes: &[u8]) {
        for byte in bytes {
            mix(hash, u64::from(*byte));
        }
    }

    let mut hash = OFFSET;
    mix(&mut hash, program.strings.len() as u64);
    for text in &program.strings {
        mix(&mut hash, text.len() as u64);
        mix_bytes(&mut hash, text.as_bytes());
    }
    mix(&mut hash, program.functions.len() as u64);
    for function in &program.functions {
        mix(&mut hash, function.name.len() as u64);
        mix_bytes(&mut hash, function.name.as_bytes());
        mix(&mut hash, function.parameters.len() as u64);
        for ty in &function.parameters {
            mix(&mut hash, u64::from(*ty as u8));
        }
        mix(&mut hash, function.local_types.len() as u64);
        for ty in &function.local_types {
            mix(&mut hash, u64::from(*ty as u8));
        }
        mix(&mut hash, function.code.len() as u64);
        for instruction in &function.code {
            mix(&mut hash, u64::from(instruction.op as u8));
            mix(&mut hash, u64::from(instruction.b));
            mix(&mut hash, u64::from(instruction.imm as u32));
        }
        mix(&mut hash, function.lines.len() as u64);
    }
    hash
}

// ---- serialization ---------------------------------------------------------

fn fnv1a32(bytes: &[u8]) -> u32 {
    let mut hash = 2_166_136_261u32;
    for byte in bytes {
        hash ^= u32::from(*byte);
        hash = hash.wrapping_mul(16_777_619);
    }
    hash
}

#[must_use]
pub fn serialize_program(program: &Program) -> Vec<u8> {
    let mut out = Vec::with_capacity(64 + program.functions.len() * 64);
    out.extend_from_slice(b"ELNB");
    out.extend_from_slice(&kFormatVersion.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&(program.strings.len() as u32).to_le_bytes());
    out.extend_from_slice(&(program.functions.len() as u32).to_le_bytes());
    for text in &program.strings {
        out.extend_from_slice(&(text.len() as u32).to_le_bytes());
        out.extend_from_slice(text.as_bytes());
    }
    for function in &program.functions {
        let name_index = program
            .strings
            .iter()
            .position(|text| text == &function.name)
            .unwrap_or(0);
        out.extend_from_slice(&(name_index as u32).to_le_bytes());
        out.extend_from_slice(&(function.parameters.len() as u32).to_le_bytes());
        out.extend_from_slice(&(function.local_types.len() as u32).to_le_bytes());
        for ty in &function.local_types {
            out.push(*ty as u8);
        }
        out.push(function.return_type as u8);
        out.extend_from_slice(&(function.code.len() as u32).to_le_bytes());
        for instruction in &function.code {
            out.push(instruction.op as u8);
            out.push(instruction.a);
            out.extend_from_slice(&instruction.b.to_le_bytes());
            out.extend_from_slice(&(instruction.imm as u32).to_le_bytes());
        }
        for line in &function.lines {
            out.extend_from_slice(&line.to_le_bytes());
        }
    }
    out.extend_from_slice(&fnv1a32(&out).to_le_bytes());
    out
}

struct Reader<'a> {
    bytes: &'a [u8],
    position: usize,
    end: usize,
}

impl Reader<'_> {
    fn take(&mut self, count: usize) -> Result<&[u8], String> {
        let end = self
            .position
            .checked_add(count)
            .ok_or_else(|| "offset overflow".to_string())?;
        if end > self.end {
            return Err(format!(
                "truncated bytecode at offset {} (need {} byte(s))",
                self.position, count
            ));
        }
        let slice = &self.bytes[self.position..end];
        self.position = end;
        Ok(slice)
    }

    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }

    fn u16(&mut self) -> Result<u16, String> {
        let bytes = self.take(2)?;
        Ok(u16::from_le_bytes([bytes[0], bytes[1]]))
    }

    fn u32(&mut self) -> Result<u32, String> {
        let bytes = self.take(4)?;
        Ok(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    }

    fn i32(&mut self) -> Result<i32, String> {
        self.u32().map(|value| value as i32)
    }

    fn string(&mut self, length: u32) -> Result<String, String> {
        if length > kMaxStringBytes {
            return Err(format!(
                "string length {length} exceeds the {} byte limit",
                kMaxStringBytes
            ));
        }
        let bytes = self.take(length as usize)?;
        String::from_utf8(bytes.to_vec()).map_err(|_| "invalid UTF-8 string".to_string())
    }
}

pub fn deserialize_program(bytes: &[u8]) -> Result<Program, String> {
    if bytes.len() < 20 {
        return Err("truncated bytecode header".to_string());
    }
    if &bytes[..4] != b"ELNB" {
        return Err("not an Elan bytecode file (bad magic)".to_string());
    }
    let version = u16::from_le_bytes([bytes[4], bytes[5]]);
    if version != kFormatVersion {
        return Err(format!(
            "unsupported bytecode version {version} (expected {kFormatVersion})"
        ));
    }
    let flags = u16::from_le_bytes([bytes[6], bytes[7]]);
    if flags != 0 {
        return Err(format!("unsupported bytecode flags 0x{flags:04x}"));
    }
    let content_end = bytes.len() - 4;
    let stored = u32::from_le_bytes([
        bytes[content_end],
        bytes[content_end + 1],
        bytes[content_end + 2],
        bytes[content_end + 3],
    ]);
    if stored != fnv1a32(&bytes[..content_end]) {
        return Err("bytecode checksum mismatch".to_string());
    }
    let mut reader = Reader {
        bytes,
        position: 8,
        end: content_end,
    };
    let string_count = reader.u32()?;
    let function_count = reader.u32()?;
    if string_count > kMaxStrings {
        return Err(format!(
            "bytecode string count {string_count} exceeds the limit"
        ));
    }
    if function_count > kMaxFunctions {
        return Err(format!(
            "bytecode function count {function_count} exceeds the limit"
        ));
    }
    let mut program = Program::default();
    for _ in 0..string_count {
        let length = reader.u32()?;
        program.strings.push(reader.string(length)?);
    }
    for index in 0..function_count {
        let name_index = reader.u32()?;
        let Some(name) = program.strings.get(name_index as usize).cloned() else {
            return Err("function name index is out of range".to_string());
        };
        let parameter_count = reader.u32()?;
        if parameter_count > kMaxParameters {
            return Err("function parameter count is out of range".to_string());
        }
        let local_count = reader.u32()?;
        if local_count > kMaxLocals {
            return Err("function local count is out of range".to_string());
        }
        if parameter_count > local_count {
            return Err(format!(
                "function '{name}' parameter count exceeds its local count"
            ));
        }
        let mut local_types = Vec::with_capacity(local_count as usize);
        for _ in 0..local_count {
            let raw = reader.u8()?;
            let Some(ty) = Type::from_raw(raw) else {
                return Err(format!("function '{name}' has invalid local type {raw}"));
            };
            local_types.push(ty);
        }
        let raw = reader.u8()?;
        let Some(return_type) = Type::from_raw(raw) else {
            return Err(format!("function '{name}' has invalid return type {raw}"));
        };
        let code_count = reader.u32()?;
        if code_count > kMaxInstructions {
            return Err("function instruction count is out of range".to_string());
        }
        let mut code = Vec::with_capacity(code_count as usize);
        for pc in 0..code_count {
            let raw = reader.u8()?;
            let Some(op) = Op::from_raw(raw) else {
                return Err(format!(
                    "function '{name}' pc {pc} has unknown opcode {raw}"
                ));
            };
            let a = reader.u8()?;
            let b = reader.u16()?;
            let imm = reader.i32()?;
            code.push(Instruction { op, a, b, imm });
        }
        let mut lines = Vec::with_capacity(code_count as usize);
        for _ in 0..code_count {
            lines.push(reader.u32()?);
        }
        program.functions.push(Function {
            name,
            parameters: local_types[..parameter_count as usize].to_vec(),
            local_types,
            return_type,
            code,
            lines,
        });
        let _ = index;
    }
    if reader.position != content_end {
        return Err("trailing bytes after the function table".to_string());
    }
    verify_program(&program)?;
    Ok(program)
}

// ---- disassembly -----------------------------------------------------------

#[must_use]
pub fn disassemble_program(program: &Program) -> String {
    let mut out = format!(
        "; Elan bytecode v{}: {} string(s), {} function(s)\n",
        kFormatVersion,
        program.strings.len(),
        program.functions.len()
    );
    for function in &program.functions {
        let parameters = function
            .parameters
            .iter()
            .map(|ty| ty.name())
            .collect::<Vec<_>>()
            .join(", ");
        out.push_str(&format!(
            "fn {}({}) -> {} locals={}\n",
            function.name,
            parameters,
            function.return_type.name(),
            function.local_types.len()
        ));
        for (pc, instruction) in function.code.iter().enumerate() {
            let line = function.lines.get(pc).copied().unwrap_or(0);
            let line_text = if line == 0 {
                "-".to_string()
            } else {
                line.to_string()
            };
            out.push_str(&format!(
                "  {line_text:>4}  {pc:04}  {:<14}",
                instruction.op.name()
            ));
            match instruction.op {
                Op::PushI32 => out.push_str(&instruction.imm.to_string()),
                Op::PushF32 => {
                    let value = f32::from_bits(instruction.imm as u32);
                    if value.is_nan() {
                        out.push_str("nan");
                    } else if value.is_infinite() {
                        out.push_str(if value < 0.0 { "-inf" } else { "inf" });
                    } else {
                        out.push_str(&format_f64_g9(f64::from(value)));
                    }
                }
                Op::PushBool => out.push_str(if instruction.imm != 0 {
                    "true"
                } else {
                    "false"
                }),
                Op::PushString | Op::CallHost => {
                    match usize::try_from(instruction.imm)
                        .ok()
                        .and_then(|index| program.strings.get(index))
                    {
                        Some(text) => out.push_str(&quote_string(text)),
                        None => out.push_str(&format!("<string#{}>", instruction.imm)),
                    }
                    if instruction.op == Op::CallHost {
                        out.push_str(&format!(" ({} args)", instruction.b));
                    }
                }
                Op::LoadLocal | Op::StoreLocal => {
                    out.push_str(&format!("#{}", instruction.imm));
                }
                Op::Jump | Op::JumpIfFalse | Op::JumpIfTrue => {
                    out.push_str(&format!("-> {:04}", instruction.imm));
                }
                Op::Call => match usize::try_from(instruction.imm)
                    .ok()
                    .and_then(|index| program.functions.get(index))
                {
                    Some(callee) => {
                        out.push_str(&format!("{} ({} args)", callee.name, instruction.b));
                    }
                    None => out.push_str(&format!("<function#> ({})", instruction.b)),
                },
                _ => {}
            }
            out.push('\n');
        }
        out.push('\n');
    }
    out
}
