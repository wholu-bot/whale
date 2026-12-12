//! HRIR dataset, bake pipeline, and manifest loader, ported from
//! `AudioHrirDataset.h/.cpp`, `AudioHrirBake.h/.cpp`, and
//! `AudioHrirManifest.h/.cpp`. Whale ships a *modeled* dataset only:
//! the manifest loader rejects `provenance: "measured"`.

use crate::convolution_stereo::AudioConvolutionStereo;
use crate::hrtf_ir::synthesize_hrir_irs;
use std::f32::consts::PI;
use std::path::{Component, Path, PathBuf};

/// One modeled-HRIR direction: four mono WAV paths for the 2x2 matrix.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HrirDirection {
    pub azimuth_rad: f32,
    pub elevation_rad: f32,
    pub ll: String,
    pub lr: String,
    pub rl: String,
    pub rr: String,
}

fn wrap_azimuth(mut value: f32) -> f32 {
    if !value.is_finite() {
        return 0.0;
    }
    while value > PI {
        value -= 2.0 * PI;
    }
    while value < -PI {
        value += 2.0 * PI;
    }
    value
}

/// Ingests a modeled-HRIR dataset and installs the nearest direction
/// (wrapped azimuth + clamped elevation, ties by dataset order).
#[derive(Debug, Default)]
pub struct AudioHrirDataset {
    entries: Vec<HrirDirection>,
    poison_recycled_rows: bool,
}

impl AudioHrirDataset {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn load(&mut self, entries: &[HrirDirection]) -> bool {
        self.entries = entries.to_vec();
        for entry in &self.entries {
            if !entry.azimuth_rad.is_finite()
                || !entry.elevation_rad.is_finite()
                || entry.ll.is_empty()
                || entry.lr.is_empty()
                || entry.rl.is_empty()
                || entry.rr.is_empty()
            {
                self.entries.clear();
                return false;
            }
        }
        true
    }

    #[must_use]
    pub fn size(&self) -> usize {
        self.entries.len()
    }
    pub fn clear(&mut self) {
        self.entries.clear();
    }
    pub fn set_poison_recycled_rows(&mut self, enabled: bool) {
        self.poison_recycled_rows = enabled;
    }
    #[must_use]
    pub const fn poison_recycled_rows(&self) -> bool {
        self.poison_recycled_rows
    }
    #[must_use]
    pub fn entries(&self) -> &[HrirDirection] {
        &self.entries
    }

    pub fn set_nearest(
        &self,
        convolver: &mut AudioConvolutionStereo,
        azimuth_rad: f32,
        elevation_rad: f32,
    ) -> bool {
        let azimuth = wrap_azimuth(azimuth_rad);
        let elevation = (if elevation_rad.is_finite() {
            elevation_rad
        } else {
            0.0
        })
        .clamp(-0.5 * PI, 0.5 * PI);
        let mut best: Option<&HrirDirection> = None;
        let mut best_distance = 0.0f32;
        for entry in &self.entries {
            let delta_azimuth = (azimuth - wrap_azimuth(entry.azimuth_rad)).abs();
            let delta_elevation = (elevation - entry.elevation_rad).abs();
            let distance = delta_azimuth + delta_elevation;
            if best.is_none() || distance < best_distance {
                best = Some(entry);
                best_distance = distance;
            }
        }
        let Some(best) = best else {
            return false;
        };
        convolver.set_poison_recycled_rows(self.poison_recycled_rows);
        let mut installed = true;
        installed &=
            convolver.set_response_file(crate::convolution_stereo::StereoSlot::LL, &best.ll);
        installed &=
            convolver.set_response_file(crate::convolution_stereo::StereoSlot::LR, &best.lr);
        installed &=
            convolver.set_response_file(crate::convolution_stereo::StereoSlot::RL, &best.rl);
        installed &=
            convolver.set_response_file(crate::convolution_stereo::StereoSlot::RR, &best.rr);
        installed
    }
}

/// Writes a 16-bit PCM mono RIFF/WAVE file. Samples clamp to [-1, 1].
pub fn write_mono_wav(path: &Path, samples: &[f32], sample_rate: u32) -> Result<(), String> {
    if sample_rate == 0 {
        return Err("wav sample rate is zero".to_string());
    }
    let data_bytes = samples.len() as u64 * 2;
    if data_bytes > 0xFFFF_FFFF {
        return Err("wav data exceeds 4 GiB".to_string());
    }
    let mut bytes: Vec<u8> = Vec::with_capacity(44 + data_bytes as usize);
    let put_u32 = |bytes: &mut Vec<u8>, value: u32| {
        bytes.extend_from_slice(&value.to_le_bytes());
    };
    let put_u16 = |bytes: &mut Vec<u8>, value: u16| {
        bytes.extend_from_slice(&value.to_le_bytes());
    };
    bytes.extend_from_slice(b"RIFF");
    put_u32(&mut bytes, 36 + data_bytes as u32);
    bytes.extend_from_slice(b"WAVE");
    bytes.extend_from_slice(b"fmt ");
    put_u32(&mut bytes, 16);
    put_u16(&mut bytes, 1);
    put_u16(&mut bytes, 1);
    put_u32(&mut bytes, sample_rate);
    put_u32(&mut bytes, sample_rate * 2);
    put_u16(&mut bytes, 2);
    put_u16(&mut bytes, 16);
    bytes.extend_from_slice(b"data");
    put_u32(&mut bytes, data_bytes as u32);
    for &sample in samples {
        let sample = if sample.is_finite() { sample } else { 0.0 }.clamp(-1.0, 1.0);
        let pcm = (sample * 32767.0).round() as i16;
        put_u16(&mut bytes, pcm as u16);
    }
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create wav directory {}: {e}", parent.display()))?;
        }
    }
    std::fs::write(path, &bytes)
        .map_err(|e| format!("failed to open wav for writing: {}: {e}", path.display()))
}

/// Bakes `directions` (azimuth, elevation pairs in radians) into WAV
/// files under `directory`, named `hrir_<index>_ll.wav` etc., and
/// returns entries ready for [`AudioHrirDataset::load`].
pub fn bake_hrir_dataset(
    directory: &Path,
    directions: &[(f32, f32)],
    sample_rate: u32,
) -> Result<Vec<HrirDirection>, String> {
    let mut entries = Vec::with_capacity(directions.len());
    for (index, &(azimuth, elevation)) in directions.iter().enumerate() {
        let irs = synthesize_hrir_irs(azimuth, elevation, sample_rate);
        let stem = format!("hrir_{index}");
        let write = |suffix: &str, ir: &[f32]| -> Result<String, String> {
            let target = directory.join(format!("{stem}_{suffix}.wav"));
            write_mono_wav(&target, ir, sample_rate)?;
            Ok(target.to_string_lossy().into_owned())
        };
        let mut entry = HrirDirection {
            azimuth_rad: azimuth,
            elevation_rad: elevation,
            ..Default::default()
        };
        entry.ll = write("ll", &irs.ll)?;
        entry.lr = write("lr", &irs.lr)?;
        entry.rl = write("rl", &irs.rl)?;
        entry.rr = write("rr", &irs.rr)?;
        entries.push(entry);
    }
    Ok(entries)
}

// ---- Manifest ----

#[derive(Clone, Debug, Default, PartialEq)]
pub struct HrirManifest {
    pub version: u32,
    pub provenance: String,
    pub sample_rate: u32,
    pub ir_frames: u32,
    pub directions: Vec<HrirDirection>,
}

/// Minimal JSON value for the manifest reader (bounded nesting).
#[derive(Clone, Debug)]
#[allow(dead_code)]
enum JsonValue {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<JsonValue>),
    Object(Vec<(String, JsonValue)>),
}

impl JsonValue {
    fn member(&self, key: &str) -> Option<&JsonValue> {
        match self {
            JsonValue::Object(items) => items.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }
    fn as_str(&self) -> Option<&str> {
        match self {
            JsonValue::String(s) => Some(s),
            _ => None,
        }
    }
    fn as_number(&self) -> Option<f64> {
        match self {
            JsonValue::Number(n) => Some(*n),
            _ => None,
        }
    }
}

struct JsonParser<'a> {
    text: &'a [u8],
    pos: usize,
    depth: u32,
    error: String,
}

impl<'a> JsonParser<'a> {
    fn new(text: &'a str) -> Self {
        Self {
            text: text.as_bytes(),
            pos: 0,
            depth: 0,
            error: String::new(),
        }
    }
    fn fail(&mut self, message: &str) -> bool {
        if self.error.is_empty() {
            self.error = message.to_string();
        }
        false
    }
    fn skip_ws(&mut self) {
        while self.pos < self.text.len()
            && matches!(self.text[self.pos], b' ' | b'\t' | b'\n' | b'\r')
        {
            self.pos += 1;
        }
    }
    fn parse(&mut self) -> Option<JsonValue> {
        self.skip_ws();
        let value = self.parse_value()?;
        self.skip_ws();
        if self.pos != self.text.len() {
            self.fail("trailing characters after JSON value");
            return None;
        }
        Some(value)
    }
    fn parse_value(&mut self) -> Option<JsonValue> {
        self.skip_ws();
        if self.pos >= self.text.len() {
            self.fail("unexpected end of JSON");
            return None;
        }
        match self.text[self.pos] {
            b'{' | b'[' => {
                if self.depth >= 64 {
                    self.fail("nesting is too deep");
                    return None;
                }
                self.depth += 1;
                let c = self.text[self.pos];
                let value = if c == b'{' {
                    self.parse_object()
                } else {
                    self.parse_array()
                };
                self.depth -= 1;
                value
            }
            b'"' => {
                let s = self.parse_string()?;
                Some(JsonValue::String(s))
            }
            b't' => self.literal("true", JsonValue::Bool(true)),
            b'f' => self.literal("false", JsonValue::Bool(false)),
            b'n' => self.literal("null", JsonValue::Null),
            b'-' | b'0'..=b'9' => self.parse_number(),
            _ => {
                self.fail("unexpected character in JSON");
                None
            }
        }
    }
    fn literal(&mut self, word: &str, value: JsonValue) -> Option<JsonValue> {
        if self.text.len() < self.pos + word.len()
            || &self.text[self.pos..self.pos + word.len()] != word.as_bytes()
        {
            self.fail("invalid JSON literal");
            return None;
        }
        self.pos += word.len();
        Some(value)
    }
    fn parse_object(&mut self) -> Option<JsonValue> {
        self.pos += 1;
        self.skip_ws();
        let mut items = Vec::new();
        if self.pos < self.text.len() && self.text[self.pos] == b'}' {
            self.pos += 1;
            return Some(JsonValue::Object(items));
        }
        loop {
            self.skip_ws();
            if self.pos >= self.text.len() || self.text[self.pos] != b'"' {
                self.fail("expected object key");
                return None;
            }
            let key = self.parse_string()?;
            self.skip_ws();
            if self.pos >= self.text.len() || self.text[self.pos] != b':' {
                self.fail("expected ':' after object key");
                return None;
            }
            self.pos += 1;
            let value = self.parse_value()?;
            items.push((key, value));
            self.skip_ws();
            if self.pos >= self.text.len() {
                self.fail("unterminated object");
                return None;
            }
            let separator = self.text[self.pos];
            self.pos += 1;
            if separator == b'}' {
                break;
            }
            if separator != b',' {
                self.fail("expected ',' or '}' in object");
                return None;
            }
        }
        Some(JsonValue::Object(items))
    }
    fn parse_array(&mut self) -> Option<JsonValue> {
        self.pos += 1;
        self.skip_ws();
        let mut items = Vec::new();
        if self.pos < self.text.len() && self.text[self.pos] == b']' {
            self.pos += 1;
            return Some(JsonValue::Array(items));
        }
        loop {
            let value = self.parse_value()?;
            items.push(value);
            self.skip_ws();
            if self.pos >= self.text.len() {
                self.fail("unterminated array");
                return None;
            }
            let separator = self.text[self.pos];
            self.pos += 1;
            if separator == b']' {
                break;
            }
            if separator != b',' {
                self.fail("expected ',' or ']' in array");
                return None;
            }
        }
        Some(JsonValue::Array(items))
    }
    fn hex4(&mut self) -> Option<u32> {
        if self.pos + 4 > self.text.len() {
            self.fail("short \\u escape");
            return None;
        }
        let mut value = 0u32;
        for i in 0..4 {
            let c = self.text[self.pos + i];
            value <<= 4;
            value |= match c {
                b'0'..=b'9' => c as u32 - '0' as u32,
                b'a'..=b'f' => c as u32 - 'a' as u32 + 10,
                b'A'..=b'F' => c as u32 - 'A' as u32 + 10,
                _ => {
                    self.fail("invalid \\u escape");
                    return None;
                }
            };
        }
        self.pos += 4;
        Some(value)
    }
    fn parse_string(&mut self) -> Option<String> {
        self.pos += 1;
        let mut out = String::new();
        while self.pos < self.text.len() {
            let c = self.text[self.pos];
            self.pos += 1;
            if c == b'"' {
                return Some(out);
            }
            if c < 0x20 {
                self.fail("control character in string");
                return None;
            }
            if c != b'\\' {
                // Copy one UTF-8 char (input is &str, bytes are valid UTF-8).
                let start = self.pos - 1;
                let ch_len = utf8_len(self.text[start]);
                let slice = &self.text[start..(start + ch_len).min(self.text.len())];
                out.push_str(std::str::from_utf8(slice).unwrap_or(""));
                self.pos = start + ch_len;
                continue;
            }
            if self.pos >= self.text.len() {
                self.fail("unfinished escape");
                return None;
            }
            let escape = self.text[self.pos];
            self.pos += 1;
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
                    let mut code = self.hex4()?;
                    if (0xD800..=0xDBFF).contains(&code)
                        && self.pos + 2 <= self.text.len()
                        && self.text[self.pos] == b'\\'
                        && self.text[self.pos + 1] == b'u'
                    {
                        self.pos += 2;
                        let low = self.hex4()?;
                        if !(0xDC00..=0xDFFF).contains(&low) {
                            self.fail("invalid surrogate pair");
                            return None;
                        }
                        code = 0x1_0000 + ((code - 0xD800) << 10) + (low - 0xDC00);
                    }
                    out.push(char::from_u32(code).unwrap_or('\u{FFFD}'));
                }
                _ => {
                    self.fail("invalid string escape");
                    return None;
                }
            }
        }
        self.fail("unterminated string");
        None
    }
    fn parse_number(&mut self) -> Option<JsonValue> {
        let begin = self.pos;
        if self.pos < self.text.len() && self.text[self.pos] == b'-' {
            self.pos += 1;
        }
        if self.pos >= self.text.len() {
            self.fail("invalid number");
            return None;
        }
        if self.text[self.pos] == b'0' {
            self.pos += 1;
        } else if (b'1'..=b'9').contains(&self.text[self.pos]) {
            while self.pos < self.text.len() && self.text[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        } else {
            self.fail("invalid number");
            return None;
        }
        if self.pos < self.text.len() && self.text[self.pos] == b'.' {
            self.pos += 1;
            if self.pos >= self.text.len() || !self.text[self.pos].is_ascii_digit() {
                self.fail("invalid number fraction");
                return None;
            }
            while self.pos < self.text.len() && self.text[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        if self.pos < self.text.len() && matches!(self.text[self.pos], b'e' | b'E') {
            self.pos += 1;
            if self.pos < self.text.len() && matches!(self.text[self.pos], b'+' | b'-') {
                self.pos += 1;
            }
            if self.pos >= self.text.len() || !self.text[self.pos].is_ascii_digit() {
                self.fail("invalid number exponent");
                return None;
            }
            while self.pos < self.text.len() && self.text[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        let token = std::str::from_utf8(&self.text[begin..self.pos]).ok()?;
        let value: f64 = token.parse().ok()?;
        if !value.is_finite() {
            self.fail("non-finite number");
            return None;
        }
        Some(JsonValue::Number(value))
    }
}

fn utf8_len(first: u8) -> usize {
    if first < 0x80 {
        1
    } else if first >= 0xF0 {
        4
    } else if first >= 0xE0 {
        3
    } else {
        2
    }
}

fn read_u32(parent: &JsonValue, key: &str) -> Result<u32, String> {
    let number = parent
        .member(key)
        .and_then(JsonValue::as_number)
        .ok_or_else(|| format!("missing or non-numeric '{key}'"))?;
    if !number.is_finite() || !(0.0..=4_294_967_295.0).contains(&number) || number.fract() != 0.0 {
        return Err(format!("invalid '{key}': expected a non-negative integer"));
    }
    Ok(number as u32)
}

fn read_angle(parent: &JsonValue, key: &str) -> Result<f32, String> {
    let degrees = parent
        .member(key)
        .and_then(JsonValue::as_number)
        .ok_or_else(|| format!("missing or non-numeric '{key}'"))? as f32;
    if !degrees.is_finite() {
        return Err(format!("non-finite '{key}'"));
    }
    Ok(degrees * PI / 180.0)
}

fn confined_relative_path(raw: &str) -> Result<PathBuf, String> {
    if raw.is_empty() {
        return Err("empty WAV path".to_string());
    }
    let relative = Path::new(raw);
    // Absolute or drive-qualified paths are rejected (covers "C:hrir.wav").
    if relative.is_absolute()
        || relative
            .components()
            .any(|c| matches!(c, Component::RootDir | Component::Prefix(_)))
    {
        return Err(format!("absolute WAV path is not allowed: {raw}"));
    }
    for component in relative.components() {
        if component.as_os_str() == ".." {
            return Err(format!("WAV path escapes the manifest directory: {raw}"));
        }
    }
    Ok(relative.to_path_buf())
}

/// Parses and strictly validates a JSON HRIR manifest at `path`.
/// Paths in the returned entries are resolved against the manifest
/// directory. Errors are prefixed with `hrir manifest:`.
#[allow(clippy::field_reassign_with_default)] // sequential manifest decode
pub fn load_hrir_manifest(path: &Path) -> Result<HrirManifest, String> {
    let set_error = |message: String| -> String { format!("hrir manifest: {message}") };
    let text = std::fs::read_to_string(path)
        .map_err(|_| set_error(format!("cannot open manifest: {}", path.display())))?;
    let mut parser = JsonParser::new(&text);
    let root = parser
        .parse()
        .ok_or_else(|| set_error(parser.error.clone()))?;
    if !matches!(root, JsonValue::Object(_)) {
        return Err(set_error("root must be a JSON object".to_string()));
    }
    let mut manifest = HrirManifest::default();
    manifest.version = read_u32(&root, "version").map_err(set_error)?;
    if manifest.version != 1 {
        return Err(set_error(format!(
            "unsupported version {} (expected 1)",
            manifest.version
        )));
    }
    let provenance = root
        .member("provenance")
        .and_then(JsonValue::as_str)
        .ok_or_else(|| set_error("missing or non-string 'provenance'".to_string()))?;
    manifest.provenance = provenance.to_string();
    if manifest.provenance == "measured" {
        return Err(set_error(
            "provenance 'measured' is not accepted; Whale ships modeled HRIR data only".to_string(),
        ));
    }
    if manifest.provenance != "modeled" {
        return Err(set_error(format!(
            "unsupported provenance '{}'; expected 'modeled'",
            manifest.provenance
        )));
    }
    if root.member("sample_rate_hz").is_some() {
        manifest.sample_rate = read_u32(&root, "sample_rate_hz").map_err(set_error)?;
    } else {
        manifest.sample_rate = read_u32(&root, "sample_rate").map_err(set_error)?;
    }
    if manifest.sample_rate == 0 {
        return Err(set_error("'sample_rate_hz' must be positive".to_string()));
    }
    manifest.ir_frames = read_u32(&root, "ir_frames").map_err(set_error)?;
    if manifest.ir_frames == 0 {
        return Err(set_error("'ir_frames' must be positive".to_string()));
    }

    let manifest_dir = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .map_or_else(
            || std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")),
            Path::to_path_buf,
        );
    let manifest_dir = std::fs::canonicalize(&manifest_dir).unwrap_or(manifest_dir);

    let directions = match root.member("directions") {
        Some(JsonValue::Array(items)) => items.clone(),
        _ => return Err(set_error("'directions' must be an array".to_string())),
    };
    for (index, item) in directions.iter().enumerate() {
        let where_ = format!("direction {index}: ");
        if !matches!(item, JsonValue::Object(_)) {
            return Err(set_error(format!("{where_}expected an object")));
        }
        let mut entry = HrirDirection::default();
        entry.azimuth_rad =
            read_angle(item, "azimuth_deg").map_err(|e| set_error(format!("{where_}{e}")))?;
        entry.elevation_rad =
            read_angle(item, "elevation_deg").map_err(|e| set_error(format!("{where_}{e}")))?;
        let files = item
            .member("files")
            .ok_or_else(|| set_error(format!("{where_}'files' must be an object")))?;
        let read_slot = |slot: &str| -> Result<String, String> {
            let field = files
                .member(slot)
                .and_then(JsonValue::as_str)
                .ok_or_else(|| format!("missing 'files.{slot}'"))?;
            let relative = confined_relative_path(field)?;
            let resolved = manifest_dir.join(&relative);
            if !resolved.is_file() {
                return Err(format!("missing WAV file: {}", resolved.display()));
            }
            Ok(resolved.to_string_lossy().into_owned())
        };
        entry.ll = read_slot("ll").map_err(|e| set_error(format!("{where_}{e}")))?;
        entry.lr = read_slot("lr").map_err(|e| set_error(format!("{where_}{e}")))?;
        entry.rl = read_slot("rl").map_err(|e| set_error(format!("{where_}{e}")))?;
        entry.rr = read_slot("rr").map_err(|e| set_error(format!("{where_}{e}")))?;
        manifest.directions.push(entry);
    }
    Ok(manifest)
}
