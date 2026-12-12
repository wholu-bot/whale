//! Value/opcode/program types. Ported from Types.h and Bytecode.h.

pub const kFormatVersion: u16 = 1;
pub const kMaxFunctions: u32 = 4096;
pub const kMaxStrings: u32 = 65536;
pub const kMaxParameters: u32 = 32;
pub const kMaxLocals: u32 = 65535;
pub const kMaxInstructions: u32 = 1_000_000;
pub const kMaxStringBytes: u32 = 1 << 20;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Type {
    Unit = 0,
    I32 = 1,
    F32 = 2,
    Bool = 3,
    String = 4,
}

impl Type {
    #[must_use]
    pub fn from_raw(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Unit),
            1 => Some(Self::I32),
            2 => Some(Self::F32),
            3 => Some(Self::Bool),
            4 => Some(Self::String),
            _ => None,
        }
    }

    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Unit => "unit",
            Self::I32 => "i32",
            Self::F32 => "f32",
            Self::Bool => "bool",
            Self::String => "string",
        }
    }
}

/// Quotes a string the way the C++ `quote_string` does: printable ASCII
/// passthrough, short escapes for `\\`, `"`, `\n`, `\r`, `\t`, `\0`, and
/// `\xNN` for every other byte.
#[must_use]
pub(crate) fn quote_string(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for byte in text.bytes() {
        match byte {
            b'\\' => out.push_str("\\\\"),
            b'"' => out.push_str("\\\""),
            b'\n' => out.push_str("\\n"),
            b'\r' => out.push_str("\\r"),
            b'\t' => out.push_str("\\t"),
            0 => out.push_str("\\0"),
            0x20..=0x7E => out.push(char::from(byte)),
            _ => out.push_str(&format!("\\x{byte:02x}")),
        }
    }
    out.push('"');
    out
}

/// Formats `value` the way C++ `std::format("{:.9g}")` does: 9 significant
/// digits, trailing zeros removed, exponent form when the decimal exponent
/// is below -4 or at least 9.
#[must_use]
pub(crate) fn format_f64_g9(value: f64) -> String {
    if value == 0.0 {
        return if value.is_sign_negative() {
            "-0".to_string()
        } else {
            "0".to_string()
        };
    }
    // One leading digit, eight fractional digits: exactly 9 significant
    // digits, correctly rounded by Rust's float formatting.
    let scientific = format!("{value:.8e}");
    let (sign, rest) = match scientific.strip_prefix('-') {
        Some(stripped) => ("-", stripped),
        None => ("", scientific.as_str()),
    };
    let (mantissa, exponent_text) = rest.split_once('e').expect("scientific format has e");
    let exponent: i32 = exponent_text.parse().expect("scientific exponent parses");
    let digits: String = mantissa.chars().filter(|c| *c != '.').collect();
    debug_assert_eq!(digits.len(), 9);

    if !(-4..9).contains(&exponent) {
        let mut rendered = String::new();
        rendered.push_str(sign);
        rendered.push_str(&digits[..1]);
        let fraction = digits[1..].trim_end_matches('0');
        if !fraction.is_empty() {
            rendered.push('.');
            rendered.push_str(fraction);
        }
        rendered.push('e');
        rendered.push(if exponent >= 0 { '+' } else { '-' });
        rendered.push_str(&format!("{:02}", exponent.abs()));
        return rendered;
    }

    let int_digits = exponent + 1;
    let mut rendered = String::new();
    rendered.push_str(sign);
    if int_digits <= 0 {
        rendered.push_str("0.");
        for _ in 0..-int_digits {
            rendered.push('0');
        }
        rendered.push_str(digits.trim_end_matches('0'));
    } else if (int_digits as usize) >= digits.len() {
        rendered.push_str(&digits);
        for _ in digits.len()..(int_digits as usize) {
            rendered.push('0');
        }
    } else {
        let split = int_digits as usize;
        rendered.push_str(&digits[..split]);
        let fraction = digits[split..].trim_end_matches('0');
        if !fraction.is_empty() {
            rendered.push('.');
            rendered.push_str(fraction);
        }
    }
    rendered
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Value {
    pub ty: Type,
    pub data: u32,
}

impl Value {
    #[must_use]
    pub fn unit() -> Self {
        Self {
            ty: Type::Unit,
            data: 0,
        }
    }
    #[must_use]
    pub fn i32(value: i32) -> Self {
        Self {
            ty: Type::I32,
            data: value as u32,
        }
    }
    #[must_use]
    pub fn f32_bits(bits: u32) -> Self {
        Self {
            ty: Type::F32,
            data: bits,
        }
    }
    #[must_use]
    pub fn f32(value: f32) -> Self {
        Self::f32_bits(value.to_bits())
    }
    #[must_use]
    pub fn boolean(value: bool) -> Self {
        Self {
            ty: Type::Bool,
            data: u32::from(value),
        }
    }
    #[must_use]
    pub fn string(index: u32) -> Self {
        Self {
            ty: Type::String,
            data: index,
        }
    }
    #[must_use]
    pub fn as_i32(self) -> i32 {
        self.data as i32
    }
    #[must_use]
    pub fn as_f32(self) -> f32 {
        f32::from_bits(self.data)
    }
    #[must_use]
    pub fn as_bool(self) -> bool {
        self.data != 0
    }
    #[must_use]
    pub fn default_for(ty: Type) -> Self {
        match ty {
            Type::I32 => Self::i32(0),
            Type::F32 => Self::f32_bits(0),
            Type::Bool => Self::boolean(false),
            Type::String => Self::string(0),
            Type::Unit => Self::unit(),
        }
    }
}

#[must_use]
pub fn value_to_string(value: &Value, strings: &[String]) -> String {
    match value.ty {
        Type::Unit => "unit".to_string(),
        Type::I32 => value.as_i32().to_string(),
        Type::F32 => {
            let number = value.as_f32();
            if number.is_nan() {
                "nan".to_string()
            } else if number.is_infinite() {
                if number < 0.0 {
                    "-inf".to_string()
                } else {
                    "inf".to_string()
                }
            } else {
                format_f64_g9(f64::from(number))
            }
        }
        Type::Bool => {
            if value.as_bool() {
                "true".to_string()
            } else {
                "false".to_string()
            }
        }
        Type::String => match strings.get(value.data as usize) {
            Some(text) => quote_string(text),
            None => format!("<string#{}>", value.data),
        },
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Op {
    Nop = 0,
    PushI32 = 1,
    PushF32 = 2,
    PushBool = 3,
    PushString = 4,
    PushUnit = 5,
    LoadLocal = 6,
    StoreLocal = 7,
    Pop = 8,
    AddI32 = 9,
    SubI32 = 10,
    MulI32 = 11,
    DivI32 = 12,
    ModI32 = 13,
    AddF32 = 14,
    SubF32 = 15,
    MulF32 = 16,
    DivF32 = 17,
    NegI32 = 18,
    NegF32 = 19,
    CmpEqI32 = 20,
    CmpNeI32 = 21,
    CmpLtI32 = 22,
    CmpLeI32 = 23,
    CmpGtI32 = 24,
    CmpGeI32 = 25,
    CmpEqF32 = 26,
    CmpNeF32 = 27,
    CmpLtF32 = 28,
    CmpLeF32 = 29,
    CmpGtF32 = 30,
    CmpGeF32 = 31,
    CmpEqBool = 32,
    CmpNeBool = 33,
    CmpEqString = 34,
    CmpNeString = 35,
    CmpLtString = 36,
    CmpLeString = 37,
    CmpGtString = 38,
    CmpGeString = 39,
    Not = 40,
    Jump = 41,
    JumpIfFalse = 42,
    JumpIfTrue = 43,
    Call = 44,
    CallHost = 45,
    Return = 46,
}

impl Op {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Nop => "nop",
            Self::PushI32 => "push_i32",
            Self::PushF32 => "push_f32",
            Self::PushBool => "push_bool",
            Self::PushString => "push_string",
            Self::PushUnit => "push_unit",
            Self::LoadLocal => "load_local",
            Self::StoreLocal => "store_local",
            Self::Pop => "pop",
            Self::AddI32 => "add_i32",
            Self::SubI32 => "sub_i32",
            Self::MulI32 => "mul_i32",
            Self::DivI32 => "div_i32",
            Self::ModI32 => "mod_i32",
            Self::AddF32 => "add_f32",
            Self::SubF32 => "sub_f32",
            Self::MulF32 => "mul_f32",
            Self::DivF32 => "div_f32",
            Self::NegI32 => "neg_i32",
            Self::NegF32 => "neg_f32",
            Self::CmpEqI32 => "cmp_eq_i32",
            Self::CmpNeI32 => "cmp_ne_i32",
            Self::CmpLtI32 => "cmp_lt_i32",
            Self::CmpLeI32 => "cmp_le_i32",
            Self::CmpGtI32 => "cmp_gt_i32",
            Self::CmpGeI32 => "cmp_ge_i32",
            Self::CmpEqF32 => "cmp_eq_f32",
            Self::CmpNeF32 => "cmp_ne_f32",
            Self::CmpLtF32 => "cmp_lt_f32",
            Self::CmpLeF32 => "cmp_le_f32",
            Self::CmpGtF32 => "cmp_gt_f32",
            Self::CmpGeF32 => "cmp_ge_f32",
            Self::CmpEqBool => "cmp_eq_bool",
            Self::CmpNeBool => "cmp_ne_bool",
            Self::CmpEqString => "cmp_eq_string",
            Self::CmpNeString => "cmp_ne_string",
            Self::CmpLtString => "cmp_lt_string",
            Self::CmpLeString => "cmp_le_string",
            Self::CmpGtString => "cmp_gt_string",
            Self::CmpGeString => "cmp_ge_string",
            Self::Not => "not",
            Self::Jump => "jump",
            Self::JumpIfFalse => "jump_if_false",
            Self::JumpIfTrue => "jump_if_true",
            Self::Call => "call",
            Self::CallHost => "call_host",
            Self::Return => "return",
        }
    }

    #[must_use]
    pub fn from_raw(raw: u8) -> Option<Self> {
        if raw > Op::Return as u8 {
            return None;
        }
        // SAFETY-free: a match keeps the cast explicit and exhaustive.
        Some(match raw {
            0 => Self::Nop,
            1 => Self::PushI32,
            2 => Self::PushF32,
            3 => Self::PushBool,
            4 => Self::PushString,
            5 => Self::PushUnit,
            6 => Self::LoadLocal,
            7 => Self::StoreLocal,
            8 => Self::Pop,
            9 => Self::AddI32,
            10 => Self::SubI32,
            11 => Self::MulI32,
            12 => Self::DivI32,
            13 => Self::ModI32,
            14 => Self::AddF32,
            15 => Self::SubF32,
            16 => Self::MulF32,
            17 => Self::DivF32,
            18 => Self::NegI32,
            19 => Self::NegF32,
            20 => Self::CmpEqI32,
            21 => Self::CmpNeI32,
            22 => Self::CmpLtI32,
            23 => Self::CmpLeI32,
            24 => Self::CmpGtI32,
            25 => Self::CmpGeI32,
            26 => Self::CmpEqF32,
            27 => Self::CmpNeF32,
            28 => Self::CmpLtF32,
            29 => Self::CmpLeF32,
            30 => Self::CmpGtF32,
            31 => Self::CmpGeF32,
            32 => Self::CmpEqBool,
            33 => Self::CmpNeBool,
            34 => Self::CmpEqString,
            35 => Self::CmpNeString,
            36 => Self::CmpLtString,
            37 => Self::CmpLeString,
            38 => Self::CmpGtString,
            39 => Self::CmpGeString,
            40 => Self::Not,
            41 => Self::Jump,
            42 => Self::JumpIfFalse,
            43 => Self::JumpIfTrue,
            44 => Self::Call,
            45 => Self::CallHost,
            46 => Self::Return,
            _ => return None,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Instruction {
    pub op: Op,
    pub a: u8,
    pub b: u16,
    pub imm: i32,
}

impl Instruction {
    #[must_use]
    pub fn new(op: Op, imm: i32) -> Self {
        Self {
            op,
            a: 0,
            b: 0,
            imm,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Function {
    pub name: String,
    pub parameters: Vec<Type>,
    pub local_types: Vec<Type>,
    pub return_type: Type,
    pub code: Vec<Instruction>,
    pub lines: Vec<u32>,
}

#[derive(Clone, Debug, Default)]
pub struct Program {
    pub strings: Vec<String>,
    pub functions: Vec<Function>,
}

impl Program {
    #[must_use]
    pub fn find(&self, name: &str) -> Option<usize> {
        self.functions
            .iter()
            .position(|function| function.name == name)
    }
}
