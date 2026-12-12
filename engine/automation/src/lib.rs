//! Port of `engine/automation/include/whale/automation/Json.h` and
//! `engine/automation/src/Json.cpp`.
//!
//! The C++ parser walks a `string_view` by hand, rejects control bytes in
//! strings, caps nesting at 128, and validates integer arguments before
//! narrowing them for JSON-RPC dispatch. Here the same grammar is implemented
//! with byte slices and `Result`; no raw buffer is ever handed to a component
//! outside the parsed DOM.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]

pub mod ffi;

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};

const kMaxDepth: u32 = 128;

/// Process-wide strict validation gate, default OFF (v1 behavior).
static STRICT_INTEGER_VALIDATION: AtomicBool = AtomicBool::new(false);

pub fn set_strict_integer_validation(enabled: bool) {
    STRICT_INTEGER_VALIDATION.store(enabled, Ordering::Relaxed);
}

#[must_use]
pub fn strict_integer_validation_enabled() -> bool {
    STRICT_INTEGER_VALIDATION.load(Ordering::Relaxed)
}

#[derive(Clone, Debug, Default, PartialEq)]
pub enum Json {
    #[default]
    Null,
    Bool(bool),
    Integer(i64),
    Float(f64),
    String(String),
    Array(Vec<Json>),
    Object(Vec<(String, Json)>),
}

impl From<bool> for Json {
    fn from(value: bool) -> Self {
        Self::Bool(value)
    }
}
impl From<i64> for Json {
    fn from(value: i64) -> Self {
        Self::Integer(value)
    }
}
impl From<u64> for Json {
    fn from(value: u64) -> Self {
        if value <= i64::MAX as u64 {
            Self::Integer(value as i64)
        } else {
            Self::Float(value as f64)
        }
    }
}
impl From<u32> for Json {
    fn from(value: u32) -> Self {
        Self::Integer(i64::from(value))
    }
}
impl From<f64> for Json {
    fn from(value: f64) -> Self {
        if value.is_finite()
            && (-9_223_372_036_854_775_808.0..9_223_372_036_854_775_808.0).contains(&value)
            && value.floor() == value
        {
            Self::Integer(value as i64)
        } else {
            Self::Float(value)
        }
    }
}
impl From<String> for Json {
    fn from(value: String) -> Self {
        Self::String(value)
    }
}
impl From<&str> for Json {
    fn from(value: &str) -> Self {
        Self::String(value.to_string())
    }
}

impl Json {
    #[must_use]
    pub fn array() -> Self {
        Self::Array(Vec::new())
    }

    #[must_use]
    pub fn object() -> Self {
        Self::Object(Vec::new())
    }

    /// Parses one complete JSON document. Trailing data and nesting deeper
    /// than 128 are rejected, as in the C++ parser.
    pub fn parse(text: &str) -> Result<Self, String> {
        let mut parser = Parser {
            text: text.as_bytes(),
            position: 0,
        };
        parser.skip_whitespace();
        let value = parser.parse_value(0)?;
        parser.skip_whitespace();
        if parser.position != parser.text.len() {
            return Err("trailing data after JSON document".to_string());
        }
        Ok(value)
    }

    #[must_use]
    pub fn is_number(&self) -> bool {
        matches!(self, Self::Integer(_) | Self::Float(_))
    }

    #[must_use]
    pub fn as_bool(&self, fallback: bool) -> bool {
        match self {
            Self::Bool(value) => *value,
            _ => fallback,
        }
    }

    #[must_use]
    pub fn as_number(&self, fallback: f64) -> f64 {
        match self {
            Self::Integer(value) => *value as f64,
            Self::Float(value) => *value,
            _ => fallback,
        }
    }

    #[must_use]
    pub fn as_i64(&self, fallback: i64) -> i64 {
        match self {
            Self::Integer(value) => *value,
            Self::Float(value) => {
                if value.is_finite()
                    && *value >= -9_223_372_036_854_775_808.0
                    && *value < 9_223_372_036_854_775_808.0
                {
                    *value as i64
                } else {
                    fallback
                }
            }
            _ => fallback,
        }
    }

    #[must_use]
    pub fn as_u64(&self, fallback: u64) -> u64 {
        match self {
            Self::Integer(value) => {
                if *value < 0 {
                    fallback
                } else {
                    *value as u64
                }
            }
            Self::Float(value) => {
                if value.is_finite() && *value >= 0.0 && *value < 18_446_744_073_709_551_616.0 {
                    *value as u64
                } else {
                    fallback
                }
            }
            _ => fallback,
        }
    }

    #[must_use]
    pub fn as_u32(&self, fallback: u32) -> u32 {
        let value = self.as_u64(u64::from(fallback));
        if value > u64::from(u32::MAX) {
            fallback
        } else {
            value as u32
        }
    }

    #[must_use]
    pub fn as_str(&self) -> &str {
        match self {
            Self::String(value) => value.as_str(),
            _ => "",
        }
    }

    #[must_use]
    pub fn as_array(&self) -> &[Json] {
        match self {
            Self::Array(values) => values,
            _ => &[],
        }
    }

    #[must_use]
    pub fn as_object(&self) -> &[(String, Json)] {
        match self {
            Self::Object(values) => values,
            _ => &[],
        }
    }

    /// Last write wins, matching `Json::set` on the vector-backed C++ object.
    pub fn set(&mut self, key: impl Into<String>, value: impl Into<Json>) {
        let key = key.into();
        let value = value.into();
        if let Self::Object(entries) = self {
            if let Some(entry) = entries.iter_mut().find(|(name, _)| *name == key) {
                entry.1 = value;
                return;
            }
            entries.push((key, value));
        }
    }

    pub fn push(&mut self, value: Json) {
        if let Self::Array(values) = self {
            values.push(value);
        }
    }

    #[must_use]
    pub fn find(&self, key: &str) -> Option<&Json> {
        match self {
            Self::Object(entries) => entries.iter().find(|(name, _)| name == key).map(|(_, v)| v),
            _ => None,
        }
    }

    /// Compact serialization. Non-finite numbers become `null`, so the output
    /// is always valid JSON.
    #[must_use]
    pub fn dump(&self) -> String {
        let mut out = String::new();
        self.write(&mut out);
        out
    }

    fn write(&self, out: &mut String) {
        match self {
            Self::Null => out.push_str("null"),
            Self::Bool(value) => out.push_str(if *value { "true" } else { "false" }),
            Self::Integer(value) => out.push_str(&value.to_string()),
            Self::Float(value) => {
                if value.is_finite() {
                    out.push_str(&value.to_string());
                } else {
                    out.push_str("null");
                }
            }
            Self::String(value) => write_string(out, value),
            Self::Array(values) => {
                out.push('[');
                for (index, value) in values.iter().enumerate() {
                    if index != 0 {
                        out.push(',');
                    }
                    value.write(out);
                }
                out.push(']');
            }
            Self::Object(values) => {
                out.push('{');
                for (index, (key, value)) in values.iter().enumerate() {
                    if index != 0 {
                        out.push(',');
                    }
                    write_string(out, key);
                    out.push(':');
                    value.write(out);
                }
                out.push('}');
            }
        }
    }
}

fn write_string(out: &mut String, text: &str) {
    out.push('"');
    for character in text.chars() {
        match character {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{8}' => out.push_str("\\b"),
            '\u{c}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
}

struct Parser<'a> {
    text: &'a [u8],
    position: usize,
}

impl Parser<'_> {
    fn skip_whitespace(&mut self) {
        while self.position < self.text.len()
            && matches!(self.text[self.position], b' ' | b'\t' | b'\n' | b'\r')
        {
            self.position += 1;
        }
    }

    fn parse_value(&mut self, depth: u32) -> Result<Json, String> {
        if depth > kMaxDepth {
            return Err("JSON nesting is too deep".to_string());
        }
        match self.text.get(self.position).copied() {
            None => Err("unexpected end of JSON".to_string()),
            Some(b'{') => self.parse_object(depth),
            Some(b'[') => self.parse_array(depth),
            Some(b'"') => Ok(Json::String(self.parse_string()?)),
            Some(b't') => self.parse_literal(b"true", Json::Bool(true)),
            Some(b'f') => self.parse_literal(b"false", Json::Bool(false)),
            Some(b'n') => self.parse_literal(b"null", Json::Null),
            _ => self.parse_number(),
        }
    }

    fn parse_literal(&mut self, literal: &[u8], value: Json) -> Result<Json, String> {
        if self.text.get(self.position..self.position + literal.len()) == Some(literal) {
            self.position += literal.len();
            Ok(value)
        } else {
            Err("invalid JSON literal".to_string())
        }
    }

    fn parse_object(&mut self, depth: u32) -> Result<Json, String> {
        let mut object = Json::object();
        self.position += 1;
        self.skip_whitespace();
        if self.text.get(self.position) == Some(&b'}') {
            self.position += 1;
            return Ok(object);
        }
        loop {
            self.skip_whitespace();
            if self.text.get(self.position) != Some(&b'"') {
                return Err("expected a JSON object key".to_string());
            }
            let key = self.parse_string()?;
            self.skip_whitespace();
            if self.text.get(self.position) != Some(&b':') {
                return Err("expected ':' after JSON object key".to_string());
            }
            self.position += 1;
            self.skip_whitespace();
            let value = self.parse_value(depth + 1)?;
            object.set(key, value);
            self.skip_whitespace();
            match self.text.get(self.position) {
                Some(b'}') => {
                    self.position += 1;
                    return Ok(object);
                }
                Some(b',') => self.position += 1,
                None => return Err("unterminated JSON object".to_string()),
                _ => return Err("expected ',' or '}' in JSON object".to_string()),
            }
        }
    }

    fn parse_array(&mut self, depth: u32) -> Result<Json, String> {
        let mut array = Json::array();
        self.position += 1;
        self.skip_whitespace();
        if self.text.get(self.position) == Some(&b']') {
            self.position += 1;
            return Ok(array);
        }
        loop {
            self.skip_whitespace();
            let value = self.parse_value(depth + 1)?;
            array.push(value);
            self.skip_whitespace();
            match self.text.get(self.position) {
                Some(b']') => {
                    self.position += 1;
                    return Ok(array);
                }
                Some(b',') => self.position += 1,
                None => return Err("unterminated JSON array".to_string()),
                _ => return Err("expected ',' or ']' in JSON array".to_string()),
            }
        }
    }

    fn parse_string(&mut self) -> Result<String, String> {
        self.position += 1; // opening quote
        let mut out = String::new();
        loop {
            let byte = *self
                .text
                .get(self.position)
                .ok_or_else(|| "unterminated JSON string".to_string())?;
            self.position += 1;
            match byte {
                b'"' => return Ok(out),
                b'\\' => {
                    let escape = *self
                        .text
                        .get(self.position)
                        .ok_or_else(|| "unterminated JSON escape".to_string())?;
                    self.position += 1;
                    match escape {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{8}'),
                        b'f' => out.push('\u{c}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            let first = self.parse_hex4()?;
                            let code = if (0xD800..=0xDBFF).contains(&first) {
                                // A high surrogate must be followed by a low
                                // surrogate; a lone low surrogate is rejected.
                                if self.text.get(self.position..self.position + 2) != Some(b"\\u") {
                                    return Err("invalid surrogate pair".to_string());
                                }
                                self.position += 2;
                                let second = self.parse_hex4()?;
                                if !(0xDC00..=0xDFFF).contains(&second) {
                                    return Err("invalid surrogate pair".to_string());
                                }
                                0x10000 + ((first - 0xD800) << 10) + (second - 0xDC00)
                            } else if (0xDC00..=0xDFFF).contains(&first) {
                                return Err("lone low surrogate".to_string());
                            } else {
                                first
                            };
                            out.push(
                                char::from_u32(code)
                                    .ok_or_else(|| "invalid Unicode escape".to_string())?,
                            );
                        }
                        _ => return Err("invalid JSON escape".to_string()),
                    }
                }
                0..=0x1F => return Err("control byte in JSON string".to_string()),
                _ => {
                    // Re-encode the byte as a one-byte UTF-8 code point; bytes
                    // >= 0x80 are copied as-is via `from_utf8` below.
                    let start = self.position - 1;
                    while self.position < self.text.len() && self.text[self.position] >= 0x80 {
                        self.position += 1;
                    }
                    let slice = &self.text[start..self.position];
                    out.push_str(
                        std::str::from_utf8(slice)
                            .map_err(|_| "invalid UTF-8 in JSON string".to_string())?,
                    );
                }
            }
        }
    }

    fn parse_hex4(&mut self) -> Result<u32, String> {
        let bytes = self
            .text
            .get(self.position..self.position + 4)
            .ok_or_else(|| "truncated Unicode escape".to_string())?;
        self.position += 4;
        let mut value = 0u32;
        for byte in bytes {
            value = value * 16
                + match byte {
                    b'0'..=b'9' => u32::from(byte - b'0'),
                    b'a'..=b'f' => u32::from(byte - b'a') + 10,
                    b'A'..=b'F' => u32::from(byte - b'A') + 10,
                    _ => return Err("invalid Unicode escape".to_string()),
                };
        }
        Ok(value)
    }

    fn parse_number(&mut self) -> Result<Json, String> {
        let start = self.position;
        if self.text.get(self.position) == Some(&b'-') {
            self.position += 1;
        }
        match self.text.get(self.position) {
            Some(b'0') => self.position += 1,
            Some(b'1'..=b'9') => {
                while self.text.get(self.position).is_some_and(u8::is_ascii_digit) {
                    self.position += 1;
                }
            }
            _ => return Err("invalid JSON number".to_string()),
        }
        let mut floating = false;
        if self.text.get(self.position) == Some(&b'.') {
            floating = true;
            self.position += 1;
            if !self.text.get(self.position).is_some_and(u8::is_ascii_digit) {
                return Err("invalid JSON fraction".to_string());
            }
            while self.text.get(self.position).is_some_and(u8::is_ascii_digit) {
                self.position += 1;
            }
        }
        if matches!(self.text.get(self.position), Some(b'e' | b'E')) {
            floating = true;
            self.position += 1;
            if matches!(self.text.get(self.position), Some(b'+' | b'-')) {
                self.position += 1;
            }
            if !self.text.get(self.position).is_some_and(u8::is_ascii_digit) {
                return Err("invalid JSON exponent".to_string());
            }
            while self.text.get(self.position).is_some_and(u8::is_ascii_digit) {
                self.position += 1;
            }
        }
        let token = std::str::from_utf8(&self.text[start..self.position])
            .map_err(|_| "invalid JSON number".to_string())?;
        if !floating {
            if let Ok(integer) = token.parse::<i64>() {
                return Ok(Json::Integer(integer));
            }
        }
        match token.parse::<f64>() {
            Ok(number) if number.is_finite() => Ok(Json::Float(number)),
            Ok(_) => Err("JSON number is not finite".to_string()),
            Err(_) => Err("JSON number is out of range".to_string()),
        }
    }
}

// ---- strict integer argument validation ------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntegerKind {
    U32,
    U64,
    I64,
}

#[derive(Clone, Debug)]
pub struct IntegerFieldSpec {
    pub kind: IntegerKind,
    pub path: String,
    pub has_bounds: bool,
    pub min: i64,
    pub max: u64,
}

impl IntegerFieldSpec {
    #[must_use]
    pub fn u32(path: impl Into<String>) -> Self {
        Self {
            kind: IntegerKind::U32,
            path: path.into(),
            has_bounds: false,
            min: 0,
            max: 0,
        }
    }

    #[must_use]
    pub fn u64(path: impl Into<String>) -> Self {
        Self {
            kind: IntegerKind::U64,
            ..Self::u32(path)
        }
        .with_kind(IntegerKind::U64)
    }

    #[must_use]
    pub fn i64(path: impl Into<String>) -> Self {
        Self {
            kind: IntegerKind::I64,
            ..Self::u32(path)
        }
        .with_kind(IntegerKind::I64)
    }

    fn with_kind(mut self, kind: IntegerKind) -> Self {
        self.kind = kind;
        self
    }

    #[must_use]
    pub fn field(&self) -> &str {
        let end = self.path.find(['[', '.']).unwrap_or(self.path.len());
        &self.path[..end]
    }

    #[must_use]
    pub fn bounded(mut self, lower: i64, upper: u64) -> Self {
        self.has_bounds = true;
        self.min = lower;
        self.max = upper;
        self
    }
}

#[derive(Clone, Debug, Default)]
pub struct IntegerDiagnostic {
    pub field: String,
    pub kind: String,
    pub message: String,
    pub path: String,
}

impl IntegerDiagnostic {
    #[must_use]
    pub fn to_json(&self) -> Json {
        let mut value = Json::object();
        value.set("field", self.field.clone());
        value.set("kind", self.kind.clone());
        value.set("message", self.message.clone());
        value.set("path", self.path.clone());
        value
    }
}

fn fail(spec: &IntegerFieldSpec, message: impl Into<String>) -> IntegerDiagnostic {
    IntegerDiagnostic {
        field: spec.field().to_string(),
        kind: match spec.kind {
            IntegerKind::U32 => "u32",
            IntegerKind::U64 => "u64",
            IntegerKind::I64 => "i64",
        }
        .to_string(),
        message: message.into(),
        path: spec.path.clone(),
    }
}

/// Decodes one value against one spec. With the gate off this is the legacy
/// v1 decode with no rejection and no diagnostics.
pub fn check_integer_argument(
    value: &Json,
    spec: &IntegerFieldSpec,
    out: &mut u64,
) -> Result<(), IntegerDiagnostic> {
    if !strict_integer_validation_enabled() {
        *out = if spec.kind == IntegerKind::I64 {
            value.as_i64(0) as u64
        } else {
            value.as_u64(0)
        };
        return Ok(());
    }
    if !value.is_number() {
        return Err(fail(
            spec,
            "value must be a JSON number (numeric strings are not accepted)",
        ));
    }
    let number = value.as_number(0.0);
    if !number.is_finite() {
        return Err(fail(spec, "value must be finite"));
    }
    let (within_type_range, type_range_message) = match spec.kind {
        IntegerKind::U32 => (
            (0.0..=4_294_967_295.0).contains(&number),
            "value is outside the u32 type range [0, 4294967295]",
        ),
        IntegerKind::U64 => (
            (0.0..18_446_744_073_709_551_616.0).contains(&number),
            "value is outside the u64 type range [0, 18446744073709551615]",
        ),
        IntegerKind::I64 => (
            (-9_223_372_036_854_775_808.0..9_223_372_036_854_775_808.0).contains(&number),
            "value is outside the i64 type range [-9223372036854775808, 9223372036854775807]",
        ),
    };
    *out = if spec.kind == IntegerKind::I64 {
        value.as_i64(0) as u64
    } else {
        value.as_u64(0)
    };
    if spec.has_bounds {
        let outside = if spec.kind == IntegerKind::I64 {
            let signed = *out as i64;
            signed < spec.min || signed > spec.max as i64
        } else {
            *out < spec.min as u64 || *out > spec.max
        };
        if outside {
            return Err(fail(
                spec,
                format!(
                    "value is outside declared bounds from {} to {}",
                    spec.min, spec.max as i64
                ),
            ));
        }
    }
    if !within_type_range {
        return Err(fail(spec, type_range_message));
    }
    Ok(())
}

/// Pre-write pass over a method's field specs, including `name[]` expansion.
#[must_use]
pub fn validate_integer_arguments(
    params: &Json,
    specs: &[IntegerFieldSpec],
) -> Vec<IntegerDiagnostic> {
    let mut diagnostics = Vec::new();
    if !strict_integer_validation_enabled() {
        return diagnostics;
    }
    let mut element_cache: HashMap<String, IntegerFieldSpec> = HashMap::new();
    for spec in specs {
        let every_element = spec.path.ends_with("[]");
        let key = if every_element {
            &spec.path[..spec.path.len() - 2]
        } else {
            &spec.path
        };
        let Some(value) = params.find(key) else {
            continue;
        };
        if every_element {
            if !matches!(value, Json::Array(_)) {
                continue;
            }
            for (index, element) in value.as_array().iter().enumerate() {
                let mut element_spec = element_cache
                    .entry(key.to_string())
                    .or_insert_with(|| {
                        let mut copy = spec.clone();
                        copy.path = key.to_string();
                        copy
                    })
                    .clone();
                element_spec.path = format!("{key}[{index}]");
                let mut decoded = 0;
                if let Err(diagnostic) =
                    check_integer_argument(element, &element_spec, &mut decoded)
                {
                    diagnostics.push(diagnostic);
                }
            }
            continue;
        }
        let mut decoded = 0;
        if let Err(diagnostic) = check_integer_argument(value, spec, &mut decoded) {
            diagnostics.push(diagnostic);
        }
    }
    diagnostics
}

#[cfg(test)]
mod tests {
    use super::*;

    // The validation gate is process-wide, so gate-sensitive tests serialize.
    static GATE: std::sync::Mutex<()> = std::sync::Mutex::new(());

    #[test]
    fn parses_and_dumps_a_complete_document() {
        let parsed = Json::parse(r#"{"a":[1,-2,3.5,true,null,"x\n"],"b":{}}"#).unwrap();
        assert_eq!(parsed.dump(), r#"{"a":[1,-2,3.5,true,null,"x\n"],"b":{}}"#);
        assert_eq!(parsed.find("a").unwrap().as_array().len(), 6);
        assert_eq!(parsed.find("b").unwrap().as_object().len(), 0);
    }

    #[test]
    fn rejects_trailing_data_control_bytes_and_deep_nesting() {
        assert!(Json::parse("{} x").is_err());
        assert!(Json::parse("[\"a\nb\"]").is_err());
        assert!(Json::parse("[1,]").is_err());
        assert!(Json::parse("01").is_err());
        let deep = format!("{}{}", "[".repeat(130), "]".repeat(130));
        assert!(Json::parse(&deep).is_err());
    }

    #[test]
    fn non_finite_programmatic_numbers_dump_as_null() {
        let value = Json::Float(f64::NAN);
        assert_eq!(value.dump(), "null");
        let mut object = Json::object();
        object.set("n", Json::Float(f64::INFINITY));
        assert_eq!(object.dump(), r#"{"n":null}"#);
    }

    #[test]
    fn integer_helpers_match_the_cpp_narrowing_rules() {
        // A decimal above i64::MAX goes through f64 in both C++ and Rust; the
        // rounded value sits at 2^64, so the C++ fallback rule applies too.
        let value = Json::parse("9223372036854775807").unwrap();
        assert_eq!(value.as_u64(0), i64::MAX as u64);
        assert_eq!(value.as_u32(7), 7);
        assert_eq!(Json::from(-1i64).as_u64(9), 9);
        assert_eq!(Json::parse("1.9").unwrap().as_i64(0), 1);
    }

    #[test]
    fn strict_validation_keeps_v1_decode_off_by_default() {
        let _guard = GATE.lock().unwrap();
        set_strict_integer_validation(false);
        let value = Json::parse("\"7\"").unwrap();
        let spec = IntegerFieldSpec::u32("limit");
        let mut decoded = 99;
        assert!(check_integer_argument(&value, &spec, &mut decoded).is_ok());
        assert_eq!(decoded, 0); // v1: numeric string decodes to the fallback

        set_strict_integer_validation(true);
        let error = check_integer_argument(&value, &spec, &mut decoded).unwrap_err();
        assert_eq!(error.field, "limit");
        assert_eq!(error.kind, "u32");
        assert!(error.message.contains("numeric strings"));
        let mut decoded = 0;
        assert!(
            check_integer_argument(&Json::parse("4294967295.9").unwrap(), &spec, &mut decoded)
                .is_err()
        );
        assert!(check_integer_argument(&Json::parse("10").unwrap(), &spec, &mut decoded).is_ok());
        set_strict_integer_validation(false);
    }

    #[test]
    fn array_specs_expand_paths_in_order() {
        let _guard = GATE.lock().unwrap();
        set_strict_integer_validation(true);
        let params = Json::parse(r#"{"ids":[1,99,3]}"#).unwrap();
        let spec = IntegerFieldSpec::u64("ids[]").bounded(0, 10);
        let diagnostics = validate_integer_arguments(&params, &[spec]);
        assert_eq!(diagnostics.len(), 1);
        assert_eq!(diagnostics[0].path, "ids[1]");
        assert_eq!(diagnostics[0].field, "ids");
        set_strict_integer_validation(false);
    }
}
