//! Minimal JSON DOM + parser + writer helpers, ported from the JSON layer
//! inside `SceneSerialization.cpp` (numbers/strings/arrays/objects/bools,
//! `\u` escapes with surrogate pairs, depth cap 128).

#[derive(Clone, Debug, Default, PartialEq)]
pub enum JsonValue {
    #[default]
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<JsonValue>),
    Object(Vec<(String, JsonValue)>),
}
impl JsonValue {
    pub fn find(&self, key: &str) -> Option<&JsonValue> {
        match self {
            JsonValue::Object(members) => members.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }
    pub fn as_object(&self) -> Option<&Vec<(String, JsonValue)>> {
        match self {
            JsonValue::Object(m) => Some(m),
            _ => None,
        }
    }
    pub fn as_array(&self) -> Option<&Vec<JsonValue>> {
        match self {
            JsonValue::Array(a) => Some(a),
            _ => None,
        }
    }
    pub fn as_str(&self) -> Option<&str> {
        match self {
            JsonValue::String(s) => Some(s),
            _ => None,
        }
    }
}

pub struct JsonParser<'a> {
    text: &'a [u8],
    pos: usize,
}
impl<'a> JsonParser<'a> {
    pub fn new(text: &'a str) -> Self {
        Self {
            text: text.as_bytes(),
            pos: 0,
        }
    }
    pub fn parse(&mut self) -> Result<JsonValue, String> {
        self.skip_ws();
        let v = self.parse_value(0)?;
        self.skip_ws();
        if self.pos != self.text.len() {
            return Err("trailing data after JSON document".to_string());
        }
        Ok(v)
    }
    fn peek(&self) -> Option<u8> {
        self.text.get(self.pos).copied()
    }
    fn skip_ws(&mut self) {
        while matches!(self.peek(), Some(b' ' | b'\t' | b'\n' | b'\r')) {
            self.pos += 1;
        }
    }
    fn parse_value(&mut self, depth: usize) -> Result<JsonValue, String> {
        self.skip_ws();
        if depth > 128 {
            return Err("JSON nesting is too deep".to_string());
        }
        match self.peek() {
            Some(b'{') => self.parse_object(depth),
            Some(b'[') => self.parse_array(depth),
            Some(b'"') => Ok(JsonValue::String(self.parse_string()?)),
            Some(b't') => self.parse_literal("true", JsonValue::Bool(true)),
            Some(b'f') => self.parse_literal("false", JsonValue::Bool(false)),
            Some(b'n') => self.parse_literal("null", JsonValue::Null),
            Some(_) => self.parse_number(),
            None => Err("unexpected end of JSON".to_string()),
        }
    }
    fn parse_literal(&mut self, lit: &str, value: JsonValue) -> Result<JsonValue, String> {
        if self.text[self.pos..].starts_with(lit.as_bytes()) {
            self.pos += lit.len();
            Ok(value)
        } else {
            Err("invalid JSON literal".to_string())
        }
    }
    fn parse_object(&mut self, depth: usize) -> Result<JsonValue, String> {
        self.pos += 1;
        self.skip_ws();
        let mut members = Vec::new();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(JsonValue::Object(members));
        }
        loop {
            self.skip_ws();
            if self.peek() != Some(b'"') {
                return Err("expected a JSON object key".to_string());
            }
            let key = self.parse_string()?;
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err("expected ':' after a JSON object key".to_string());
            }
            self.pos += 1;
            let value = self.parse_value(depth + 1)?;
            members.push((key, value));
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                }
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(JsonValue::Object(members));
                }
                _ => return Err("expected ',' or '}' in a JSON object".to_string()),
            }
        }
    }
    fn parse_array(&mut self, depth: usize) -> Result<JsonValue, String> {
        self.pos += 1;
        self.skip_ws();
        let mut items = Vec::new();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(JsonValue::Array(items));
        }
        loop {
            let value = self.parse_value(depth + 1)?;
            items.push(value);
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                }
                Some(b']') => {
                    self.pos += 1;
                    return Ok(JsonValue::Array(items));
                }
                _ => return Err("expected ',' or ']' in a JSON array".to_string()),
            }
        }
    }
    fn parse_hex4(&mut self) -> Result<u32, String> {
        if self.pos + 4 > self.text.len() {
            return Err("truncated \\u escape".to_string());
        }
        let mut value: u32 = 0;
        for _ in 0..4 {
            let c = self.text[self.pos] as char;
            self.pos += 1;
            value <<= 4;
            value |= c.to_digit(16).ok_or("invalid hex digit in \\u escape")?;
        }
        Ok(value)
    }
    fn parse_string(&mut self) -> Result<String, String> {
        self.pos += 1; // opening quote
        let mut out = String::new();
        while self.pos < self.text.len() {
            let b = self.text[self.pos];
            self.pos += 1;
            match b {
                b'"' => return Ok(out),
                b'\\' => {
                    if self.pos >= self.text.len() {
                        return Err("unterminated JSON escape".to_string());
                    }
                    let esc = self.text[self.pos];
                    self.pos += 1;
                    match esc {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{0008}'),
                        b'f' => out.push('\u{000C}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            let mut cp = self.parse_hex4()?;
                            if (0xD800..0xDC00).contains(&cp)
                                && self.pos + 6 <= self.text.len()
                                && self.text[self.pos] == b'\\'
                                && self.text[self.pos + 1] == b'u'
                            {
                                let saved = self.pos;
                                self.pos += 2;
                                let low = self.parse_hex4()?;
                                if (0xDC00..0xE000).contains(&low) {
                                    cp = 0x10000 + ((cp - 0xD800) << 10) + (low - 0xDC00);
                                } else {
                                    self.pos = saved;
                                }
                            }
                            out.push(char::from_u32(cp).unwrap_or('\u{FFFD}'));
                        }
                        _ => return Err("invalid JSON escape".to_string()),
                    }
                }
                _ => {
                    // Re-decode one UTF-8 char starting at b.
                    let start = self.pos - 1;
                    let rest = &self.text[start..];
                    let s =
                        std::str::from_utf8(rest).map_err(|_| "invalid UTF-8 in JSON string")?;
                    let ch = s.chars().next().ok_or("unterminated JSON string")?;
                    out.push(ch);
                    self.pos = start + ch.len_utf8();
                }
            }
        }
        Err("unterminated JSON string".to_string())
    }
    fn parse_number(&mut self) -> Result<JsonValue, String> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        while matches!(self.peek(), Some(b'0'..=b'9')) {
            self.pos += 1;
        }
        if self.peek() == Some(b'.') {
            self.pos += 1;
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.pos += 1;
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.pos += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.pos += 1;
            }
        }
        if start == self.pos {
            return Err("invalid JSON value".to_string());
        }
        let token = std::str::from_utf8(&self.text[start..self.pos]).unwrap();
        token
            .parse::<f64>()
            .map(JsonValue::Number)
            .map_err(|_| "invalid JSON number".to_string())
    }
}

pub fn parse_json(text: &str) -> Result<JsonValue, String> {
    JsonParser::new(text).parse()
}

// ---- Writer helpers ----
pub fn append_escaped(out: &mut String, value: &str) {
    out.push('"');
    for ch in value.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{0008}' => out.push_str("\\b"),
            '\u{000C}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                out.push_str(&format!("\\u00{:02x}", c as u32));
            }
            c => out.push(c),
        }
    }
    out.push('"');
}
pub fn append_f32(out: &mut String, value: f32) {
    if !value.is_finite() {
        out.push('0');
        return;
    }
    // Shortest round-trip form; the C++ writer uses to_chars precision 9,
    // which can print more digits for the same f32. Values round-trip
    // identically through the reader either way.
    out.push_str(&format!("{value}"));
}
pub fn append_u32(out: &mut String, value: u32) {
    out.push_str(&value.to_string());
}
pub fn append_i32(out: &mut String, value: i32) {
    out.push_str(&value.to_string());
}
pub fn append_hex(out: &mut String, bytes: &[u8]) {
    out.push('"');
    for b in bytes {
        out.push_str(&format!("{b:02x}"));
    }
    out.push('"');
}
pub fn parse_hex(text: &str) -> Result<Vec<u8>, String> {
    if text.len() % 2 != 0 {
        return Err("odd hex length".to_string());
    }
    let mut out = Vec::with_capacity(text.len() / 2);
    let bytes = text.as_bytes();
    for i in (0..bytes.len()).step_by(2) {
        let hi = (bytes[i] as char).to_digit(16).ok_or("invalid hex digit")?;
        let lo = (bytes[i + 1] as char)
            .to_digit(16)
            .ok_or("invalid hex digit")?;
        out.push(((hi << 4) | lo) as u8);
    }
    Ok(out)
}
pub fn number_as_u32(value: Option<&JsonValue>) -> Option<u32> {
    let JsonValue::Number(n) = value? else {
        return None;
    };
    if *n < 0.0 || *n > u32::MAX as f64 || n.fract() != 0.0 {
        return None;
    }
    Some(*n as u32)
}
pub fn number_as_i32(value: Option<&JsonValue>) -> Option<i32> {
    let JsonValue::Number(n) = value? else {
        return None;
    };
    if *n < i32::MIN as f64 || *n > i32::MAX as f64 || n.fract() != 0.0 {
        return None;
    }
    Some(*n as i32)
}
