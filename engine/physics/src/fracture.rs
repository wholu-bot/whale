//! Fracture asset, canonical hash, structural validation, JSON loader and
//! procedural generation (Slab + Voronoi), ported from `FractureAsset.h/.cpp`
//! and `FractureGenerator.h/.cpp`. SplitMix64 streams and hierarchy
//! seeding match the C++ so a seed reproduces the same chunks.

use crate::math::{Quat, Vec3};

pub const K_FRACTURE_FORMAT_VERSION: u32 = 1;
pub const K_MAX_FRACTURE_CHUNKS: usize = 256;
pub const K_MAX_FRACTURE_HULL_POINTS: usize = 256;
pub const K_MAX_AUTHORED_FRACTURE_HULL_POINTS: usize = 4096;
pub const K_NO_CHUNK_PARENT: u32 = 0xFFFF_FFFF;
pub const K_MAX_FRACTURE_DEPTH: u8 = 16;
pub const K_MAX_VORONOI_CHUNKS: u32 = 32;

#[derive(Clone, Debug, PartialEq)]
pub struct FractureChunk {
    pub id: u32,
    pub parent: u32,
    pub depth: u8,
    pub local_position: Vec3,
    pub local_rotation: Quat,
    pub half_extents: Vec3,
    pub box_offset: Vec3,
    pub mass: f32,
    pub volume: f32,
    pub break_threshold: f32,
    pub health: f32,
    pub hull_points: Vec<Vec3>,
}
impl Default for FractureChunk {
    fn default() -> Self {
        Self {
            id: 0,
            parent: K_NO_CHUNK_PARENT,
            depth: 0,
            local_position: Vec3::zero(),
            local_rotation: Quat::identity(),
            half_extents: Vec3::new(0.5, 0.5, 0.5),
            box_offset: Vec3::zero(),
            mass: 1.0,
            volume: 0.0,
            break_threshold: 0.0,
            health: 0.0,
            hull_points: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct FractureAsset {
    pub name: String,
    pub hash: u64,
    pub break_threshold: f32,
    pub total_mass: f32,
    pub root_count: u32,
    pub max_depth: u8,
    pub chunks: Vec<FractureChunk>,
}
impl FractureAsset {
    pub fn is_empty(&self) -> bool {
        self.chunks.is_empty()
    }
    pub fn roots(&self) -> Vec<&FractureChunk> {
        self.chunks
            .iter()
            .filter(|c| c.parent == K_NO_CHUNK_PARENT)
            .collect()
    }
    pub fn children_of(&self, parent_id: u32) -> Vec<&FractureChunk> {
        self.chunks
            .iter()
            .filter(|c| c.parent == parent_id)
            .collect()
    }
    pub fn chunk_by_id(&self, id: u32) -> Option<&FractureChunk> {
        self.chunks.iter().find(|c| c.id == id)
    }
}

// ---- Canonical FNV-1a hash (matches C++ Fnv64 exactly) ----
struct Fnv64 {
    state: u64,
}
impl Default for Fnv64 {
    fn default() -> Self {
        Self {
            state: 14695981039346656037,
        }
    }
}
impl Fnv64 {
    fn bytes(&mut self, text: &[u8]) {
        for &b in text {
            self.state ^= b as u64;
            self.state = self.state.wrapping_mul(1099511628211);
        }
    }
    fn u32_value(&mut self, v: u32) {
        self.bytes(&v.to_le_bytes());
    }
    fn f32_value(&mut self, v: f32) {
        let canonical = if v == 0.0 { 0.0 } else { v };
        self.u32_value(canonical.to_bits());
    }
    fn vec3(&mut self, v: Vec3) {
        self.f32_value(v.x);
        self.f32_value(v.y);
        self.f32_value(v.z);
    }
    fn quat(&mut self, q: Quat) {
        self.f32_value(q.x);
        self.f32_value(q.y);
        self.f32_value(q.z);
        self.f32_value(q.w);
    }
    fn string(&mut self, s: &str) {
        self.u32_value(s.len() as u32);
        self.bytes(s.as_bytes());
    }
    fn finish(&self) -> u64 {
        self.state
    }
}

pub fn fracture_asset_hash(asset: &FractureAsset) -> u64 {
    let mut h = Fnv64::default();
    h.string("whale.fracture");
    h.u32_value(K_FRACTURE_FORMAT_VERSION);
    h.string(&asset.name);
    h.f32_value(asset.break_threshold);
    h.u32_value(asset.chunks.len() as u32);
    for chunk in &asset.chunks {
        h.u32_value(chunk.id);
        h.u32_value(chunk.parent);
        h.u32_value(chunk.depth as u32);
        h.vec3(chunk.local_position);
        h.quat(chunk.local_rotation);
        h.vec3(chunk.half_extents);
        h.vec3(chunk.box_offset);
        h.f32_value(chunk.mass);
        h.f32_value(chunk.volume);
        h.f32_value(chunk.break_threshold);
        h.f32_value(chunk.health);
        h.u32_value(chunk.hull_points.len() as u32);
        for p in &chunk.hull_points {
            h.vec3(*p);
        }
    }
    h.finish()
}

fn recompute_aggregates(asset: &mut FractureAsset) {
    asset.total_mass = 0.0;
    asset.root_count = 0;
    asset.max_depth = 0;
    for chunk in &asset.chunks {
        if chunk.parent == K_NO_CHUNK_PARENT {
            asset.root_count += 1;
            asset.total_mass += chunk.mass;
        }
        if chunk.depth > asset.max_depth {
            asset.max_depth = chunk.depth;
        }
    }
}

pub fn validate_fracture_structure(asset: &mut FractureAsset) -> Result<(), String> {
    if asset.chunks.len() > K_MAX_FRACTURE_CHUNKS {
        return Err(format!("chunk 0: more than {K_MAX_FRACTURE_CHUNKS} chunks"));
    }
    for (index, chunk) in asset.chunks.iter().enumerate() {
        let where_ = format!("chunk {index}");
        if !chunk.mass.is_finite() || chunk.mass <= 0.0 {
            return Err(format!("{where_}: mass must be a positive number"));
        }
        if !chunk.half_extents.is_finite()
            || chunk.half_extents.x <= 0.0
            || chunk.half_extents.y <= 0.0
            || chunk.half_extents.z <= 0.0
        {
            return Err(format!(
                "{where_}: half_extents must be positive and finite"
            ));
        }
        if !chunk.local_position.is_finite() {
            return Err(format!("{where_}: position must be finite"));
        }
        if !chunk.box_offset.is_finite() {
            return Err(format!("{where_}: box_offset must be finite"));
        }
        let rn = chunk.local_rotation.length_squared();
        if !rn.is_finite() || rn < 1e-8 {
            return Err(format!(
                "{where_}: rotation must be a finite, non-degenerate quaternion"
            ));
        }
        if chunk.id == K_NO_CHUNK_PARENT {
            return Err(format!("{where_}: id uses the parent sentinel"));
        }
        if asset.chunks[..index].iter().any(|c| c.id == chunk.id) {
            return Err(format!("{where_}: chunk id is duplicated"));
        }
        if chunk.parent != K_NO_CHUNK_PARENT
            && !asset.chunks[..index].iter().any(|c| c.id == chunk.parent)
        {
            return Err(format!("{where_}: parent must reference an earlier chunk"));
        }
    }
    recompute_aggregates(asset);
    if asset.root_count == 0 {
        return Err("fracture needs at least one root chunk".to_string());
    }
    for parent in asset.chunks.clone() {
        let mut child_mass = 0.0f32;
        let mut has_children = false;
        for child in &asset.chunks {
            if child.parent == parent.id {
                has_children = true;
                child_mass += child.mass;
            }
        }
        if !has_children {
            continue;
        }
        let tolerance = parent.mass * 1e-3 + 1e-4;
        if (child_mass - parent.mass).abs() > tolerance {
            return Err(format!(
                "chunk {}: child chunk masses do not sum to the parent mass",
                parent.id
            ));
        }
    }
    Ok(())
}

// ---- Minimal JSON parser for fracture pages ----
#[derive(Clone, Debug)]
enum JVal {
    Null,
    Bool,
    Number(f64),
    Str(String),
    Array(Vec<JVal>),
    Object(Vec<(String, JVal)>),
}
impl JVal {
    fn find(&self, key: &str) -> Option<&JVal> {
        match self {
            JVal::Object(m) => m.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }
    fn as_number(&self) -> Option<f64> {
        match self {
            JVal::Number(n) => Some(*n),
            _ => None,
        }
    }
    fn as_array(&self) -> Option<&Vec<JVal>> {
        match self {
            JVal::Array(a) => Some(a),
            _ => None,
        }
    }
    fn as_str(&self) -> Option<&str> {
        match self {
            JVal::Str(s) => Some(s),
            _ => None,
        }
    }
}
struct JParser<'a> {
    text: &'a [u8],
    pos: usize,
}
impl<'a> JParser<'a> {
    fn skip_ws(&mut self) {
        while matches!(self.text.get(self.pos), Some(b' ' | b'\t' | b'\n' | b'\r')) {
            self.pos += 1;
        }
    }
    fn parse(&mut self) -> Result<JVal, String> {
        self.skip_ws();
        let v = self.value(0)?;
        self.skip_ws();
        if self.pos != self.text.len() {
            return Err(format!("trailing characters at byte {}", self.pos));
        }
        Ok(v)
    }
    fn value(&mut self, depth: usize) -> Result<JVal, String> {
        self.skip_ws();
        if depth > 32 {
            return Err("JSON nesting is too deep".to_string());
        }
        match self.text.get(self.pos).copied() {
            Some(b'{') => {
                self.pos += 1;
                let mut members = Vec::new();
                self.skip_ws();
                if self.text.get(self.pos) == Some(&b'}') {
                    self.pos += 1;
                    return Ok(JVal::Object(members));
                }
                loop {
                    self.skip_ws();
                    let key = match self.value(depth + 1)? {
                        JVal::Str(s) => s,
                        _ => return Err("expected object key".to_string()),
                    };
                    self.skip_ws();
                    if self.text.get(self.pos) != Some(&b':') {
                        return Err("expected ':'".to_string());
                    }
                    self.pos += 1;
                    let v = self.value(depth + 1)?;
                    members.push((key, v));
                    self.skip_ws();
                    match self.text.get(self.pos) {
                        Some(b',') => self.pos += 1,
                        Some(b'}') => {
                            self.pos += 1;
                            return Ok(JVal::Object(members));
                        }
                        _ => return Err("expected ',' or '}'".to_string()),
                    }
                }
            }
            Some(b'[') => {
                self.pos += 1;
                let mut items = Vec::new();
                self.skip_ws();
                if self.text.get(self.pos) == Some(&b']') {
                    self.pos += 1;
                    return Ok(JVal::Array(items));
                }
                loop {
                    items.push(self.value(depth + 1)?);
                    self.skip_ws();
                    match self.text.get(self.pos) {
                        Some(b',') => self.pos += 1,
                        Some(b']') => {
                            self.pos += 1;
                            return Ok(JVal::Array(items));
                        }
                        _ => return Err("expected ',' or ']'".to_string()),
                    }
                }
            }
            Some(b'"') => Ok(JVal::Str(self.string()?)),
            Some(b't') => self.literal("true", JVal::Bool),
            Some(b'f') => self.literal("false", JVal::Bool),
            Some(b'n') => self.literal("null", JVal::Null),
            Some(_) => {
                let start = self.pos;
                while matches!(
                    self.text.get(self.pos),
                    Some(b'0'..=b'9' | b'-' | b'+' | b'.' | b'e' | b'E')
                ) {
                    self.pos += 1;
                }
                let tok =
                    std::str::from_utf8(&self.text[start..self.pos]).map_err(|_| "bad number")?;
                tok.parse::<f64>()
                    .map(JVal::Number)
                    .map_err(|_| format!("invalid number at byte {start}"))
            }
            None => Err("unexpected end of JSON".to_string()),
        }
    }
    fn literal(&mut self, lit: &str, v: JVal) -> Result<JVal, String> {
        if self.text[self.pos..].starts_with(lit.as_bytes()) {
            self.pos += lit.len();
            Ok(v)
        } else {
            Err("invalid literal".to_string())
        }
    }
    fn string(&mut self) -> Result<String, String> {
        self.pos += 1;
        let mut out = String::new();
        while self.pos < self.text.len() {
            let b = self.text[self.pos];
            self.pos += 1;
            match b {
                b'"' => return Ok(out),
                b'\\' => {
                    let esc = *self.text.get(self.pos).ok_or("unterminated escape")?;
                    self.pos += 1;
                    match esc {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{8}'),
                        b'f' => out.push('\u{c}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            let mut cp = self.hex4()?;
                            if (0xD800..0xDC00).contains(&cp)
                                && self.text.get(self.pos) == Some(&b'\\')
                                && self.text.get(self.pos + 1) == Some(&b'u')
                            {
                                self.pos += 2;
                                let low = self.hex4()?;
                                if (0xDC00..0xE000).contains(&low) {
                                    cp = 0x10000 + ((cp - 0xD800) << 10) + (low - 0xDC00);
                                }
                            }
                            out.push(char::from_u32(cp).unwrap_or('\u{FFFD}'));
                        }
                        _ => return Err("invalid escape".to_string()),
                    }
                }
                _ => {
                    let start = self.pos - 1;
                    let s =
                        std::str::from_utf8(&self.text[start..]).map_err(|_| "invalid UTF-8")?;
                    let ch = s.chars().next().ok_or("unterminated string")?;
                    out.push(ch);
                    self.pos = start + ch.len_utf8();
                }
            }
        }
        Err("unterminated string".to_string())
    }
    fn hex4(&mut self) -> Result<u32, String> {
        if self.pos + 4 > self.text.len() {
            return Err("truncated \\u escape".to_string());
        }
        let mut v = 0u32;
        for _ in 0..4 {
            let c = self.text[self.pos] as char;
            self.pos += 1;
            v = (v << 4) | c.to_digit(16).ok_or("invalid hex digit")?;
        }
        Ok(v)
    }
}

fn j_finite(v: Option<&JVal>) -> Option<f32> {
    let n = v?.as_number()?;
    if n.is_finite() && n.abs() <= f32::MAX as f64 {
        Some(n as f32)
    } else {
        None
    }
}
fn j_u32(v: Option<&JVal>) -> Option<u32> {
    let n = v?.as_number()?;
    if n >= 0.0 && n <= u32::MAX as f64 && n.fract() == 0.0 {
        Some(n as u32)
    } else {
        None
    }
}
fn j_vec3(v: Option<&JVal>) -> Option<Vec3> {
    let arr = v?.as_array()?;
    if arr.len() < 3 {
        return None;
    }
    Some(Vec3::new(
        j_finite(Some(&arr[0]))?,
        j_finite(Some(&arr[1]))?,
        j_finite(Some(&arr[2]))?,
    ))
}
fn j_quat(v: Option<&JVal>) -> Option<Quat> {
    let arr = v?.as_array()?;
    if arr.len() < 4 {
        return None;
    }
    Some(Quat::new(
        j_finite(Some(&arr[0]))?,
        j_finite(Some(&arr[1]))?,
        j_finite(Some(&arr[2]))?,
        j_finite(Some(&arr[3]))?,
    ))
}

pub fn load_fracture_asset(json: &str) -> Result<FractureAsset, String> {
    let root = JParser {
        text: json.as_bytes(),
        pos: 0,
    }
    .parse()?;
    if root.find("format").is_some() {
        match root.find("format").and_then(|v| v.as_str()) {
            Some("whale.fracture") => {}
            _ => {
                return Err("unsupported fracture format (expected \"whale.fracture\")".to_string());
            }
        }
    }
    if let Some(version) = root.find("version") {
        match j_finite(Some(version)) {
            Some(v) if v == K_FRACTURE_FORMAT_VERSION as f32 => {}
            _ => return Err("unsupported fracture version".to_string()),
        }
    }
    let mut asset = FractureAsset {
        break_threshold: 100.0,
        ..Default::default()
    };
    match root.find("name") {
        Some(n) => {
            let s = n
                .as_str()
                .filter(|s| !s.is_empty())
                .ok_or("fracture name must be a non-empty string")?;
            asset.name = s.to_string();
        }
        None => asset.name = "unnamed".to_string(),
    }
    if let Some(t) = root.find("break_threshold") {
        asset.break_threshold = j_finite(Some(t))
            .filter(|v| *v > 0.0)
            .ok_or("fracture break_threshold must be a positive number")?;
    }
    let chunks_val = root
        .find("chunks")
        .and_then(|v| v.as_array())
        .ok_or("fracture page needs a chunks array")?;
    if chunks_val.is_empty() {
        return Err("fracture chunks array must not be empty".to_string());
    }
    if chunks_val.len() > K_MAX_FRACTURE_CHUNKS {
        return Err("fracture has more chunks than kMaxFractureChunks".to_string());
    }
    let mut ids: Vec<u32> = Vec::new();
    let mut depths: Vec<u8> = Vec::new();
    for (index, source) in chunks_val.iter().enumerate() {
        let fail = |msg: &str| format!("{msg} (chunk {index})");
        if source.find("id").is_none() && source.as_array().is_some() {
            return Err(fail("chunk must be an object"));
        }
        if !matches!(source, JVal::Object(_)) {
            return Err(fail("chunk must be an object"));
        }
        let chunk_id = match source.find("id") {
            Some(id) => {
                j_u32(Some(id)).ok_or_else(|| fail("id must be an unsigned 32-bit integer"))?
            }
            None => index as u32,
        };
        let mut chunk = FractureChunk {
            id: chunk_id,
            ..FractureChunk::default()
        };
        if chunk.id == K_NO_CHUNK_PARENT {
            return Err(fail("id uses the parent sentinel"));
        }
        if ids.contains(&chunk.id) {
            return Err(fail("chunk id is duplicated"));
        }
        chunk.parent = match source.find("parent") {
            Some(p) => {
                let v = j_u32(Some(p)).ok_or_else(|| fail("parent must be a valid chunk id"))?;
                if v == K_NO_CHUNK_PARENT {
                    return Err(fail("parent must be a valid chunk id"));
                }
                v
            }
            None => K_NO_CHUNK_PARENT,
        };
        let has_depth = source.find("depth").is_some();
        if let Some(d) = source.find("depth") {
            let v = j_u32(Some(d))
                .filter(|v| *v <= 255)
                .ok_or_else(|| fail("depth must be in 0..255"))?;
            chunk.depth = v as u8;
        }
        if chunk.parent == K_NO_CHUNK_PARENT {
            if has_depth && chunk.depth != 0 {
                return Err(fail("a root chunk must have depth 0"));
            }
            chunk.depth = 0;
        } else {
            let parent_index = ids
                .iter()
                .position(|&id| id == chunk.parent)
                .ok_or_else(|| fail("parent must reference an earlier chunk"))?;
            let expected = depths[parent_index] as u32 + 1;
            if expected > K_MAX_FRACTURE_DEPTH as u32 {
                return Err(fail("chunk hierarchy is deeper than kMaxFractureDepth"));
            }
            if has_depth && chunk.depth != expected as u8 {
                return Err(fail("depth does not match the parent depth"));
            }
            chunk.depth = expected as u8;
        }
        if let Some(p) = source.find("position") {
            chunk.local_position = j_vec3(Some(p)).ok_or_else(|| fail("invalid position"))?;
        }
        if let Some(r) = source.find("rotation") {
            chunk.local_rotation = j_quat(Some(r)).ok_or_else(|| fail("invalid rotation"))?;
        }
        let mut has_extents = false;
        if let Some(e) = source.find("half_extents") {
            chunk.half_extents = j_vec3(Some(e)).ok_or_else(|| fail("invalid half_extents"))?;
            has_extents = true;
        }
        if let Some(o) = source.find("box_offset") {
            chunk.box_offset = j_vec3(Some(o)).ok_or_else(|| fail("invalid box_offset"))?;
        }
        if let Some(points) = source.find("points") {
            let arr = points
                .as_array()
                .filter(|a| !a.is_empty())
                .ok_or_else(|| fail("points must be a non-empty array"))?;
            if arr.len() > K_MAX_AUTHORED_FRACTURE_HULL_POINTS {
                return Err(fail(
                    "points has more than kMaxAuthoredFractureHullPoints vertices",
                ));
            }
            for pv in arr {
                chunk
                    .hull_points
                    .push(j_vec3(Some(pv)).ok_or_else(|| fail("invalid hull vertex"))?);
            }
            if !has_extents {
                let mut min = chunk.hull_points[0];
                let mut max = chunk.hull_points[0];
                for p in &chunk.hull_points[1..] {
                    min = min.component_min(*p);
                    max = max.component_max(*p);
                }
                chunk.half_extents = (max - min) * 0.5;
                chunk.half_extents.x = if chunk.half_extents.x > 1e-4 {
                    chunk.half_extents.x
                } else {
                    1e-4
                };
                chunk.half_extents.y = if chunk.half_extents.y > 1e-4 {
                    chunk.half_extents.y
                } else {
                    1e-4
                };
                chunk.half_extents.z = if chunk.half_extents.z > 1e-4 {
                    chunk.half_extents.z
                } else {
                    1e-4
                };
                chunk.box_offset = (max + min) * 0.5;
            }
        }
        if chunk.half_extents.x < 1e-4 || chunk.half_extents.y < 1e-4 || chunk.half_extents.z < 1e-4
        {
            return Err(fail("half_extents must be positive"));
        }
        chunk.mass = j_finite(source.find("mass"))
            .filter(|v| *v > 0.0)
            .ok_or_else(|| fail("mass must be a positive number"))?;
        if let Some(v) = source.find("volume") {
            chunk.volume = j_finite(Some(v))
                .filter(|x| *x > 0.0)
                .ok_or_else(|| fail("volume must be a positive number"))?;
        }
        if let Some(v) = source.find("health") {
            chunk.health = j_finite(Some(v))
                .filter(|x| *x >= 0.0)
                .ok_or_else(|| fail("health must be non-negative"))?;
        }
        if let Some(v) = source.find("break_threshold") {
            chunk.break_threshold = j_finite(Some(v))
                .filter(|x| *x >= 0.0)
                .ok_or_else(|| fail("break_threshold must be non-negative"))?;
        }
        ids.push(chunk.id);
        depths.push(chunk.depth);
        asset.chunks.push(chunk);
    }
    recompute_aggregates(&mut asset);
    if asset.root_count == 0 {
        return Err("fracture needs at least one root chunk".to_string());
    }
    for parent in asset.chunks.clone() {
        let mut child_mass = 0.0f32;
        let mut has_children = false;
        for child in &asset.chunks {
            if child.parent == parent.id {
                has_children = true;
                child_mass += child.mass;
            }
        }
        if has_children {
            let tolerance = parent.mass * 1e-3 + 1e-4;
            if (child_mass - parent.mass).abs() > tolerance {
                return Err("child chunk masses do not sum to the parent mass".to_string());
            }
        }
    }
    if let Some(declared) = root.find("total_mass") {
        let parsed = j_finite(Some(declared))
            .filter(|v| *v > 0.0)
            .ok_or("total_mass must be a positive number")?;
        let tolerance = parsed * 1e-3 + 1e-4;
        if (parsed - asset.total_mass).abs() > tolerance {
            return Err("total_mass does not match the sum of root chunk masses".to_string());
        }
    }
    asset.hash = fracture_asset_hash(&asset);
    if asset.hash == 0 {
        return Err("fracture hash collided with the reserved zero value".to_string());
    }
    Ok(asset)
}

// ---- Procedural generation ----
#[derive(Clone, Copy, Debug)]
struct SplitMix64 {
    state: u64,
}
impl SplitMix64 {
    fn next(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E3779B97F4A7C15);
        let mut v = self.state;
        v = (v ^ (v >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
        v = (v ^ (v >> 27)).wrapping_mul(0x94D049BB133111EB);
        v ^ (v >> 31)
    }
    fn unit(&mut self) -> f32 {
        (self.next() >> 40) as f32 * (1.0 / 16777216.0)
    }
}

fn finite_positive(v: Vec3) -> bool {
    v.is_finite() && v.x > 0.0 && v.y > 0.0 && v.z > 0.0
}
fn box_volume(he: Vec3) -> f32 {
    8.0 * he.x * he.y * he.z
}
#[derive(Clone, Copy, Debug)]
struct BoxCell {
    center: Vec3,
    half_extents: Vec3,
}
fn largest_axis(he: Vec3) -> usize {
    if he.x >= he.y && he.x >= he.z {
        0
    } else if he.y >= he.z {
        1
    } else {
        2
    }
}
fn split_box(root: BoxCell, count: u32, seed: u64) -> Vec<BoxCell> {
    let mut out = vec![root];
    if count == 0 {
        return out;
    }
    let mut rng = SplitMix64 { state: seed };
    while (out.len() as u32) < count {
        let mut victim = 0usize;
        let mut victim_volume = box_volume(out[0].half_extents);
        for (i, cell) in out.iter().enumerate().skip(1) {
            let v = box_volume(cell.half_extents);
            if v > victim_volume {
                victim = i;
                victim_volume = v;
            }
        }
        let cell = out[victim];
        let axis = largest_axis(cell.half_extents);
        let half = [
            cell.half_extents.x,
            cell.half_extents.y,
            cell.half_extents.z,
        ][axis];
        if half <= 1e-5 {
            break;
        }
        let fraction = 0.35 + 0.30 * rng.unit();
        let total = 2.0 * half;
        let left_len = total * fraction;
        let right_len = total - left_len;
        let center_axis = [cell.center.x, cell.center.y, cell.center.z][axis];
        let mut lh = [
            cell.half_extents.x,
            cell.half_extents.y,
            cell.half_extents.z,
        ];
        let mut rh = lh;
        let mut lc = [cell.center.x, cell.center.y, cell.center.z];
        let mut rc = lc;
        lh[axis] = left_len * 0.5;
        rh[axis] = right_len * 0.5;
        lc[axis] = center_axis - half + left_len * 0.5;
        rc[axis] = center_axis + half - right_len * 0.5;
        out[victim] = BoxCell {
            center: Vec3::new(lc[0], lc[1], lc[2]),
            half_extents: Vec3::new(lh[0], lh[1], lh[2]),
        };
        out.push(BoxCell {
            center: Vec3::new(rc[0], rc[1], rc[2]),
            half_extents: Vec3::new(rh[0], rh[1], rh[2]),
        });
    }
    out.sort_by(|a, b| {
        a.center
            .x
            .partial_cmp(&b.center.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                a.center
                    .y
                    .partial_cmp(&b.center.y)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| {
                a.center
                    .z
                    .partial_cmp(&b.center.z)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    });
    out
}

#[derive(Clone, Copy)]
struct Plane {
    normal: Vec3,
    offset: f32,
}
fn compute_cell(planes: &[Plane]) -> Option<(Vec3, f32, Vec<Vec3>, Vec3)> {
    let mut vertices: Vec<Vec3> = Vec::new();
    for i in 0..planes.len() {
        for j in (i + 1)..planes.len() {
            for k in (j + 1)..planes.len() {
                let (a, b, c) = (&planes[i], &planes[j], &planes[k]);
                let bc = b.normal.cross(c.normal);
                let denom = a.normal.dot(bc);
                if denom.abs() < 1e-7 {
                    continue;
                }
                let ca = c.normal.cross(a.normal);
                let ab = a.normal.cross(b.normal);
                let p = (bc * a.offset + ca * b.offset + ab * c.offset) / denom;
                if !p.is_finite() {
                    continue;
                }
                if planes.iter().all(|pl| pl.normal.dot(p) <= pl.offset + 1e-4) {
                    vertices.push(p);
                }
            }
        }
    }
    vertices.dedup_by(|a, b| (*a - *b).length_squared() <= 1e-8);
    if vertices.len() < 4 {
        return None;
    }
    let mut signed_volume = 0.0f32;
    let mut weighted = Vec3::zero();
    for plane in planes {
        let mut face: Vec<Vec3> = vertices
            .iter()
            .copied()
            .filter(|v| (plane.normal.dot(*v) - plane.offset).abs() <= 1e-4)
            .collect();
        if face.len() < 3 {
            continue;
        }
        let reference = if plane.normal.x.abs() < plane.normal.y.abs() {
            if plane.normal.x.abs() < plane.normal.z.abs() {
                Vec3::unit_x()
            } else {
                Vec3::unit_z()
            }
        } else if plane.normal.y.abs() < plane.normal.z.abs() {
            Vec3::unit_y()
        } else {
            Vec3::unit_z()
        };
        let u = reference.cross(plane.normal).normalized();
        if u.length_squared() <= 0.0 {
            continue;
        }
        let v_axis = plane.normal.cross(u);
        let mut center = Vec3::zero();
        for p in &face {
            center += *p;
        }
        center = center / face.len() as f32;
        face.sort_by(|a, b| {
            let da = *a - center;
            let db = *b - center;
            let aa = da.dot(v_axis).atan2(da.dot(u));
            let bb = db.dot(v_axis).atan2(db.dot(u));
            aa.partial_cmp(&bb).unwrap_or(std::cmp::Ordering::Equal)
        });
        for idx in 1..face.len() - 1 {
            let (a, b, c) = (face[0], face[idx], face[idx + 1]);
            let tetra = a.dot(b.cross(c)) / 6.0;
            signed_volume += tetra;
            weighted += (a + b + c) * (tetra / 4.0);
        }
    }
    if !signed_volume.is_finite() || signed_volume.abs() <= 1e-9 {
        return None;
    }
    let centroid = weighted / signed_volume;
    if !centroid.is_finite() {
        return None;
    }
    let volume = signed_volume.abs();
    let mut min = Vec3::new(1e30, 1e30, 1e30);
    let mut max = Vec3::new(-1e30, -1e30, -1e30);
    let mut hull = Vec::with_capacity(vertices.len());
    for v in &vertices {
        let local = *v - centroid;
        hull.push(local);
        min = min.component_min(local);
        max = max.component_max(local);
    }
    let half = Vec3::new(
        min.x.abs().max(max.x.abs()).max(1e-4),
        min.y.abs().max(max.y.abs()).max(1e-4),
        min.z.abs().max(max.z.abs()).max(1e-4),
    );
    Some((centroid, volume, hull, half))
}

fn hierarchy_family(children: u32, levels: u32) -> u64 {
    if children == 0 {
        return 1;
    }
    let mut family = 1u64;
    let mut term = 1u64;
    for _ in 0..levels {
        if term > K_MAX_FRACTURE_CHUNKS as u64 {
            return K_MAX_FRACTURE_CHUNKS as u64 + 1;
        }
        term *= children as u64;
        family += term;
        if family > K_MAX_FRACTURE_CHUNKS as u64 {
            return K_MAX_FRACTURE_CHUNKS as u64 + 1;
        }
    }
    family
}

fn append_children(
    parent: &FractureChunk,
    child_count: u32,
    seed: u64,
    chunks: &mut Vec<FractureChunk>,
) -> u32 {
    if child_count == 0 {
        return 0;
    }
    let boxes = split_box(
        BoxCell {
            center: Vec3::zero(),
            half_extents: parent.half_extents,
        },
        child_count,
        seed,
    );
    let parent_box_volume = box_volume(parent.half_extents);
    if parent_box_volume <= 0.0 {
        return 0;
    }
    let source_volume = if parent.volume > 0.0 {
        parent.volume
    } else {
        parent_box_volume
    };
    let mut assigned = 0.0f32;
    let mut appended = 0u32;
    for (i, bx) in boxes.iter().enumerate() {
        let mut child = FractureChunk {
            id: chunks.len() as u32,
            parent: parent.id,
            depth: parent.depth + 1,
            local_position: bx.center,
            half_extents: bx.half_extents,
            ..Default::default()
        };
        child.volume = source_volume * (box_volume(bx.half_extents) / parent_box_volume);
        child.mass = parent.mass * (box_volume(bx.half_extents) / parent_box_volume);
        if i + 1 == boxes.len() {
            child.mass = parent.mass - assigned;
        }
        if child.mass <= 0.0 {
            child.mass = 1e-6;
        }
        assigned += child.mass;
        chunks.push(child);
        appended += 1;
    }
    appended
}

fn append_hierarchy(
    chunks: &mut Vec<FractureChunk>,
    root_count: u32,
    levels: u32,
    children: u32,
    seed: u64,
    out_max_depth: &mut u8,
) {
    if levels == 0 || children == 0 || root_count == 0 {
        return;
    }
    let mut parents: Vec<u32> = (0..root_count).collect();
    for depth in 1..=levels {
        let first = chunks.len();
        for &parent_index in &parents {
            let parent = chunks[parent_index as usize].clone();
            let mut child_seed = seed
                .wrapping_mul(0xD1342543DE82EF95)
                .wrapping_add((parent_index as u64).wrapping_mul(0x9E3779B97F4A7C15));
            if depth > 1 {
                child_seed ^= (depth as u64).wrapping_mul(0x94D049BB133111EB);
            }
            append_children(&parent, children, child_seed, chunks);
        }
        if chunks.len() == first {
            break;
        }
        let end = chunks.len();
        parents = (first..end).map(|i| i as u32).collect();
        *out_max_depth = depth as u8;
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FracturePattern {
    #[default]
    Slab = 0,
    Voronoi = 1,
}
pub fn fracture_pattern_name(p: FracturePattern) -> &'static str {
    match p {
        FracturePattern::Slab => "slab",
        FracturePattern::Voronoi => "voronoi",
    }
}

#[derive(Clone, Copy, Debug)]
pub struct FractureGenerationParams {
    pub half_extents: Vec3,
    pub seed: u32,
    pub chunk_budget: u32,
    pub density: f32,
    pub break_threshold: f32,
    pub hierarchy_children: u32,
    pub hierarchy_levels: u32,
    pub pattern: FracturePattern,
}
impl Default for FractureGenerationParams {
    fn default() -> Self {
        Self {
            half_extents: Vec3::new(0.5, 0.5, 0.5),
            seed: 1,
            chunk_budget: 8,
            density: 1000.0,
            break_threshold: 100.0,
            hierarchy_children: 0,
            hierarchy_levels: 1,
            pattern: FracturePattern::Slab,
        }
    }
}

pub struct FractureGenerationResult {
    pub asset: FractureAsset,
    pub ok: bool,
    pub error: String,
}
impl FractureGenerationResult {
    fn err(msg: &str) -> Self {
        Self {
            asset: FractureAsset::default(),
            ok: false,
            error: msg.to_string(),
        }
    }
}

pub fn generate_fracture(params: &FractureGenerationParams) -> FractureGenerationResult {
    if !finite_positive(params.half_extents) {
        return FractureGenerationResult::err("half_extents must be finite and positive");
    }
    let max_extent = params
        .half_extents
        .x
        .max(params.half_extents.y)
        .max(params.half_extents.z);
    if max_extent > 1e6 {
        return FractureGenerationResult::err("half_extents exceed the supported world scale");
    }
    if !params.density.is_finite() || params.density <= 0.0 {
        return FractureGenerationResult::err("density must be finite and positive");
    }
    if !params.break_threshold.is_finite() || params.break_threshold <= 0.0 {
        return FractureGenerationResult::err("break_threshold must be finite and positive");
    }
    let mut budget = if params.chunk_budget == 0 {
        1
    } else {
        params.chunk_budget
    };
    budget = budget.min(K_MAX_FRACTURE_CHUNKS as u32);
    if params.pattern == FracturePattern::Voronoi {
        budget = budget.min(K_MAX_VORONOI_CHUNKS);
    }
    let requested_children = params.hierarchy_children;
    let mut requested_levels = if params.hierarchy_levels == 0 {
        1
    } else {
        params.hierarchy_levels
    };
    requested_levels = requested_levels.min(K_MAX_FRACTURE_DEPTH as u32);
    let mut hierarchy_levels = 0u32;
    let mut root_budget = budget;
    let mut children_per_root = 0u32;
    if requested_children > 0 && budget > 1 {
        if requested_levels <= 1 {
            let groups = if requested_children >= budget {
                budget
            } else {
                budget.min(requested_children + 1)
            };
            root_budget = (budget / groups).max(1);
            children_per_root = requested_children.min((budget - root_budget) / root_budget.max(1));
            hierarchy_levels = if children_per_root > 0 { 1 } else { 0 };
        } else {
            let mut levels = requested_levels;
            let mut family = hierarchy_family(requested_children, levels);
            while levels > 1 && family > budget as u64 {
                levels -= 1;
                family = hierarchy_family(requested_children, levels);
            }
            if family > budget as u64 {
                let groups = if requested_children >= budget {
                    budget
                } else {
                    budget.min(requested_children + 1)
                };
                root_budget = (budget / groups).max(1);
                children_per_root =
                    requested_children.min((budget - root_budget) / root_budget.max(1));
                hierarchy_levels = if children_per_root > 0 { 1 } else { 0 };
            } else {
                hierarchy_levels = levels;
                root_budget = ((budget as u64) / family).max(1) as u32;
                children_per_root = requested_children;
            }
        }
    }
    if params.pattern == FracturePattern::Voronoi {
        root_budget = root_budget.min(K_MAX_VORONOI_CHUNKS);
    }

    let mut result = FractureGenerationResult {
        asset: FractureAsset::default(),
        ok: false,
        error: String::new(),
    };
    result.asset.name = format!(
        "generated_{}_{}",
        fracture_pattern_name(params.pattern),
        params.seed
    );
    result.asset.break_threshold = params.break_threshold;
    let root_count: u32;
    let mut max_depth = 0u8;

    match params.pattern {
        FracturePattern::Slab => {
            let roots = split_box(
                BoxCell {
                    center: Vec3::zero(),
                    half_extents: params.half_extents,
                },
                root_budget,
                (params.seed as u64).wrapping_mul(0x9E3779B97F4A7C15),
            );
            for root in &roots {
                let volume = box_volume(root.half_extents);
                result.asset.chunks.push(FractureChunk {
                    id: result.asset.chunks.len() as u32,
                    local_position: root.center,
                    half_extents: root.half_extents,
                    volume,
                    mass: volume * params.density,
                    ..Default::default()
                });
            }
            let target_mass = box_volume(params.half_extents) * params.density;
            if !result.asset.chunks.is_empty() {
                let sum: f32 = result.asset.chunks.iter().map(|c| c.mass).sum();
                let scale = if sum > 0.0 { target_mass / sum } else { 1.0 };
                for c in &mut result.asset.chunks {
                    c.mass *= scale;
                }
            }
            root_count = result.asset.chunks.len() as u32;
            if children_per_root > 0 {
                append_hierarchy(
                    &mut result.asset.chunks,
                    root_count,
                    hierarchy_levels,
                    children_per_root,
                    params.seed as u64,
                    &mut max_depth,
                );
            }
        }
        FracturePattern::Voronoi => {
            let cells = voronoi_cells(params.half_extents, root_budget, params.seed as u64);
            if cells.is_empty() {
                return FractureGenerationResult::err("voronoi generation produced no valid cells");
            }
            let source_volume = box_volume(params.half_extents);
            let measured: f32 = cells.iter().map(|c| c.1).sum();
            let volume_scale = if measured > 0.0 {
                source_volume / measured
            } else {
                1.0
            };
            for (centroid, volume, hull, half) in &cells {
                let vol = volume * volume_scale;
                result.asset.chunks.push(FractureChunk {
                    id: result.asset.chunks.len() as u32,
                    local_position: *centroid,
                    half_extents: *half,
                    volume: vol,
                    mass: vol * params.density,
                    hull_points: hull.clone(),
                    ..Default::default()
                });
            }
            root_count = result.asset.chunks.len() as u32;
            if children_per_root > 0 {
                append_hierarchy(
                    &mut result.asset.chunks,
                    root_count,
                    hierarchy_levels,
                    children_per_root,
                    params.seed as u64,
                    &mut max_depth,
                );
            }
        }
    }

    // Finalize.
    if result.asset.chunks.is_empty() {
        return FractureGenerationResult::err("fracture generation produced no chunks");
    }
    let mut mass_sum = 0.0f32;
    for c in &result.asset.chunks {
        if c.parent == K_NO_CHUNK_PARENT {
            mass_sum += c.mass;
        }
    }
    if !mass_sum.is_finite() || mass_sum <= 0.0 {
        return FractureGenerationResult::err("fracture generation produced an invalid root mass");
    }
    result.asset.total_mass = mass_sum;
    result.asset.root_count = root_count;
    result.asset.max_depth = max_depth;
    result.asset.hash = fracture_asset_hash(&result.asset);
    if result.asset.hash == 0 {
        return FractureGenerationResult::err(
            "fracture generation produced the reserved zero hash",
        );
    }
    result.ok = true;
    result
}

fn voronoi_cells(
    half_extents: Vec3,
    cell_count: u32,
    seed: u64,
) -> Vec<(Vec3, f32, Vec<Vec3>, Vec3)> {
    if cell_count == 0 {
        return Vec::new();
    }
    let mut rng = SplitMix64 {
        state: seed ^ 0xD1B54A32D192ED03,
    };
    let mut sites: Vec<Vec3> = Vec::new();
    for index in 0..cell_count {
        let margin = 0.18f32;
        let x = (-1.0 + 2.0 * (0.5 / cell_count as f32 + index as f32 / cell_count as f32))
            * (1.0 - margin);
        let y = (rng.unit() * 2.0 - 1.0) * (1.0 - margin);
        let z = (rng.unit() * 2.0 - 1.0) * (1.0 - margin);
        sites.push(Vec3::new(
            x * half_extents.x,
            y * half_extents.y,
            z * half_extents.z,
        ));
    }
    let box_planes = [
        Plane {
            normal: Vec3::unit_x(),
            offset: half_extents.x,
        },
        Plane {
            normal: -Vec3::unit_x(),
            offset: half_extents.x,
        },
        Plane {
            normal: Vec3::unit_y(),
            offset: half_extents.y,
        },
        Plane {
            normal: -Vec3::unit_y(),
            offset: half_extents.y,
        },
        Plane {
            normal: Vec3::unit_z(),
            offset: half_extents.z,
        },
        Plane {
            normal: -Vec3::unit_z(),
            offset: half_extents.z,
        },
    ];
    let mut cells: Vec<(Vec3, f32, Vec<Vec3>, Vec3)> = Vec::new();
    for (index, site) in sites.iter().enumerate() {
        let mut planes: Vec<Plane> = box_planes.to_vec();
        for (other_index, other) in sites.iter().enumerate() {
            if other_index == index {
                continue;
            }
            let delta = *other - *site;
            if delta.length_squared() <= 1e-10 {
                continue;
            }
            let normal = delta.normalized();
            planes.push(Plane {
                normal,
                offset: normal.dot((*site + *other) * 0.5),
            });
        }
        if let Some(cell) = compute_cell(&planes) {
            cells.push(cell);
        }
    }
    cells.sort_by(|a, b| {
        a.0.x
            .partial_cmp(&b.0.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                a.0.y
                    .partial_cmp(&b.0.y)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| {
                a.0.z
                    .partial_cmp(&b.0.z)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal))
    });
    cells
}
