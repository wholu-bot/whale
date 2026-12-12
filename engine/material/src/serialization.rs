//! `.whalematerial` text documents (v1 graph-only, v2 with closure table).
//! Ported from `MaterialSerialization.h/.cpp`. The format is line-based and
//! deterministic: nodes sorted by id, edges sorted by destination pin.

use crate::closure::{ClosureMaterial, ClosureType, MaterialClosure, kMaxClosureCount};
use crate::graph::{MaterialGraph, MaterialProperty, Node, NodeKind, kInvalidNode};
use crate::types::{ComponentMask, ValueType, Vec3, Vec4};

pub const kMaterialDocumentVersion: u32 = 2;
pub const kMaterialDocumentMinVersion: u32 = 1;
pub const kMaterialDocumentFormat: &str = "whalematerial";
pub const kLaminaSceneExtension: &str = "lamina.materials";

const OUTPUT_COUNT: usize = 8;

#[derive(Clone, Debug)]
pub struct MaterialDocument {
    pub name: String,
    pub graph: MaterialGraph,
    pub closures: ClosureMaterial,
    pub has_closures: bool,
    pub version: u32,
}

impl Default for MaterialDocument {
    fn default() -> Self {
        Self {
            name: "Material".to_string(),
            graph: MaterialGraph::default(),
            closures: ClosureMaterial::default(),
            has_closures: false,
            version: kMaterialDocumentVersion,
        }
    }
}

fn write_f32(value: f32) -> String {
    // C++ writes with max_digits10 significant digits, default float format.
    // Rust's Display is shortest-round-trip, which parses back to the same
    // f32 for any token this writer emits.
    format!("{value:.9}")
        .trim_end_matches('0')
        .trim_end_matches('.')
        .to_string()
}

fn write_quoted(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for character in text.chars() {
        match character {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            other => out.push(other),
        }
    }
    out.push('"');
    out
}

#[must_use]
pub fn serialize_material_document(document: &MaterialDocument, version: u32) -> String {
    let mut out = format!("{kMaterialDocumentFormat} {version}\n");
    out += &format!("name {}\n", write_quoted(&document.name));

    let mut nodes: Vec<&Node> = document.graph.nodes().iter().collect();
    nodes.sort_by_key(|node| node.id);
    out += &format!("nodes {}\n", nodes.len());
    for node in nodes {
        out += &format!(
            "node {} {} {} {} {} {} {} {} {} {} {} {}",
            node.id,
            node.kind as u32,
            node.value_type as u32,
            write_f32(node.value.x),
            write_f32(node.value.y),
            write_f32(node.value.z),
            write_f32(node.value.w),
            node.mask as u32,
            write_f32(node.scalar),
            u32::from(node.boolean),
            node.collection_id,
            write_quoted(&node.name)
        );
        if version >= 2 {
            out += &format!(
                " {} {} {} {} {} {} {} {} {} {} {} {} {}",
                node.closure_type,
                node.closure_flags,
                write_f32(node.closure_params.x),
                write_f32(node.closure_params.y),
                write_f32(node.closure_params.z),
                write_f32(node.closure_params.w),
                write_f32(node.closure_f0.x),
                write_f32(node.closure_f0.y),
                write_f32(node.closure_f0.z),
                write_f32(node.closure_f0.w),
                write_f32(node.closure_normal.x),
                write_f32(node.closure_normal.y),
                write_f32(node.closure_normal.z)
            );
        }
        out.push('\n');
    }

    let mut edges = document.graph.edges().to_vec();
    edges.sort_by_key(|edge| (edge.to, edge.to_pin, edge.from, edge.from_output));
    out += &format!("edges {}\n", edges.len());
    for edge in edges {
        out += &format!(
            "edge {} {} {} {}\n",
            edge.from, edge.from_output, edge.to, edge.to_pin
        );
    }

    out += &format!("outputs {OUTPUT_COUNT}\n");
    for index in 0..OUTPUT_COUNT as u32 {
        let property = MaterialProperty::from_index(index).expect("index in range");
        let output = document.graph.output(property);
        out += &format!("output {index} {} {}\n", output.node, output.output);
    }

    if version >= 2 {
        let count = if document.has_closures {
            (document.closures.closure_count as usize).min(kMaxClosureCount)
        } else {
            0
        };
        out += &format!(
            "closures {} {}\n",
            count,
            u32::from(document.closures.coverage_mask)
        );
        for closure in document.closures.closures.iter().take(count) {
            out += &format!(
                "closure {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {} {}\n",
                closure.ty as u32,
                write_f32(closure.weight),
                write_f32(closure.base_color.x),
                write_f32(closure.base_color.y),
                write_f32(closure.base_color.z),
                write_f32(closure.metallic),
                write_f32(closure.roughness),
                write_f32(closure.ior),
                write_f32(closure.f0.x),
                write_f32(closure.f0.y),
                write_f32(closure.f0.z),
                write_f32(closure.normal.x),
                write_f32(closure.normal.y),
                write_f32(closure.normal.z),
                write_f32(closure.thickness),
                write_f32(closure.layer_mask),
                write_f32(closure.emissive.x),
                write_f32(closure.emissive.y),
                write_f32(closure.emissive.z)
            );
        }
    }
    out.push_str("end\n");
    out
}

fn tokenize(line: &str) -> Vec<String> {
    let mut tokens = Vec::new();
    let mut chars = line.chars().peekable();
    while let Some(character) = chars.next() {
        if character.is_whitespace() {
            continue;
        }
        if character == '"' {
            let mut token = String::new();
            let mut escaped = false;
            for next in chars.by_ref() {
                if escaped {
                    match next {
                        'n' => token.push('\n'),
                        'r' => token.push('\r'),
                        other => token.push(other),
                    }
                    escaped = false;
                } else if next == '\\' {
                    escaped = true;
                } else if next == '"' {
                    break;
                } else {
                    token.push(next);
                }
            }
            tokens.push(token);
        } else {
            let mut token = String::new();
            token.push(character);
            while let Some(&next) = chars.peek() {
                if next.is_whitespace() {
                    break;
                }
                token.push(chars.next().unwrap());
            }
            tokens.push(token);
        }
    }
    tokens
}

struct Lines<'a> {
    lines: std::str::Lines<'a>,
}

impl<'a> Lines<'a> {
    fn next_non_empty(&mut self) -> Option<String> {
        for line in self.lines.by_ref() {
            let trimmed = line.trim_matches([' ', '\t', '\r']);
            if !trimmed.is_empty() {
                return Some(trimmed.to_string());
            }
        }
        None
    }
}

fn parse_f32(token: &str) -> Result<f32, String> {
    token
        .parse::<f32>()
        .map_err(|_| format!("invalid float '{token}'"))
}

fn kind_from_raw(raw: u32) -> Option<NodeKind> {
    Some(match raw {
        0 => NodeKind::Constant,
        1 => NodeKind::ScalarParameter,
        2 => NodeKind::VectorParameter,
        3 => NodeKind::TextureParameter,
        4 => NodeKind::CollectionScalarParameter,
        5 => NodeKind::CollectionVectorParameter,
        6 => NodeKind::UV,
        7 => NodeKind::VertexColor,
        8 => NodeKind::WorldNormal,
        9 => NodeKind::WorldPosition,
        10 => NodeKind::TextureSample,
        11 => NodeKind::Add,
        12 => NodeKind::Subtract,
        13 => NodeKind::Multiply,
        14 => NodeKind::Divide,
        15 => NodeKind::Min,
        16 => NodeKind::Max,
        17 => NodeKind::Lerp,
        18 => NodeKind::Clamp,
        19 => NodeKind::Saturate,
        20 => NodeKind::Abs,
        21 => NodeKind::OneMinus,
        22 => NodeKind::Frac,
        23 => NodeKind::Floor,
        24 => NodeKind::Sin,
        25 => NodeKind::Cos,
        26 => NodeKind::Sqrt,
        27 => NodeKind::Power,
        28 => NodeKind::Dot,
        29 => NodeKind::Normalize,
        30 => NodeKind::Cross,
        31 => NodeKind::ComponentMask,
        32 => NodeKind::StaticSwitch,
        33 => NodeKind::Fresnel,
        34 => NodeKind::Closure,
        _ => return None,
    })
}

pub fn parse_material_document(text: &str) -> Result<MaterialDocument, String> {
    let mut document = MaterialDocument::default();
    let mut lines = Lines {
        lines: text.lines(),
    };

    let header = lines
        .next_non_empty()
        .ok_or_else(|| "empty material document".to_string())?;
    let tokens = tokenize(&header);
    if tokens.len() < 2 || tokens[0] != kMaterialDocumentFormat {
        return Err("expected 'whalematerial <version>' header".to_string());
    }
    let version: u32 = tokens[1]
        .parse()
        .map_err(|_| "expected 'whalematerial <version>' header".to_string())?;
    if !(kMaterialDocumentMinVersion..=kMaterialDocumentVersion).contains(&version) {
        return Err(format!("unsupported material document version {version}"));
    }
    document.version = version;

    let name_line = lines
        .next_non_empty()
        .ok_or_else(|| "missing material name".to_string())?;
    let tokens = tokenize(&name_line);
    if tokens.first().map(String::as_str) != Some("name") || tokens.len() < 2 {
        return Err("expected 'name'".to_string());
    }
    document.name = tokens[1].clone();

    let line = lines
        .next_non_empty()
        .ok_or_else(|| "missing node table".to_string())?;
    let tokens = tokenize(&line);
    if tokens.first().map(String::as_str) != Some("nodes") || tokens.len() < 2 {
        return Err("expected 'nodes <count>'".to_string());
    }
    let node_count: usize = tokens[1]
        .parse()
        .map_err(|_| "expected 'nodes <count>'".to_string())?;

    let mut graph = MaterialGraph::new();
    for _ in 0..node_count {
        let line = lines
            .next_non_empty()
            .ok_or_else(|| "truncated node table".to_string())?;
        let tokens = tokenize(&line);
        if tokens.first().map(String::as_str) != Some("node") || tokens.len() < 13 {
            return Err("malformed node record".to_string());
        }
        let parse_u64 = |index: usize| {
            tokens[index]
                .parse::<u64>()
                .map_err(|_| "malformed node record".to_string())
        };
        let id = parse_u64(1)?;
        let kind_raw: u32 = tokens[2]
            .parse()
            .map_err(|_| "malformed node record".to_string())?;
        let value_type_raw: u32 = tokens[3]
            .parse()
            .map_err(|_| "malformed node record".to_string())?;
        let mask_raw: u32 = tokens[8]
            .parse()
            .map_err(|_| "malformed node record".to_string())?;
        if kind_from_raw(kind_raw).is_none()
            || value_type_raw > ValueType::Texture as u32
            || mask_raw > ComponentMask::RGB as u32
        {
            return Err("node record has an out-of-range enum".to_string());
        }
        let mut node = Node {
            id,
            kind: kind_from_raw(kind_raw).unwrap(),
            value: Vec4::new(
                parse_f32(&tokens[4])?,
                parse_f32(&tokens[5])?,
                parse_f32(&tokens[6])?,
                parse_f32(&tokens[7])?,
            ),
            value_type: match value_type_raw {
                0 => ValueType::Invalid,
                1 => ValueType::Bool,
                2 => ValueType::Scalar,
                3 => ValueType::Vector2,
                4 => ValueType::Vector3,
                5 => ValueType::Vector4,
                _ => ValueType::Texture,
            },
            mask: match mask_raw {
                0 => ComponentMask::RGBA,
                1 => ComponentMask::R,
                2 => ComponentMask::G,
                3 => ComponentMask::B,
                4 => ComponentMask::A,
                5 => ComponentMask::RG,
                6 => ComponentMask::GB,
                _ => ComponentMask::RGB,
            },
            scalar: parse_f32(&tokens[9])?,
            boolean: tokens[10] != "0",
            collection_id: tokens[11]
                .parse()
                .map_err(|_| "malformed node record".to_string())?,
            name: tokens[12].clone(),
            ..Node::default()
        };
        if version >= 2 {
            if tokens.len() < 13 + 13 {
                return Err("v2 node record is missing the closure payload".to_string());
            }
            node.closure_type = tokens[13]
                .parse()
                .map_err(|_| "malformed node record".to_string())?;
            node.closure_flags = tokens[14]
                .parse()
                .map_err(|_| "malformed node record".to_string())?;
            node.closure_params = Vec4::new(
                parse_f32(&tokens[15])?,
                parse_f32(&tokens[16])?,
                parse_f32(&tokens[17])?,
                parse_f32(&tokens[18])?,
            );
            node.closure_f0 = Vec4::new(
                parse_f32(&tokens[19])?,
                parse_f32(&tokens[20])?,
                parse_f32(&tokens[21])?,
                parse_f32(&tokens[22])?,
            );
            node.closure_normal = Vec4::new(
                parse_f32(&tokens[23])?,
                parse_f32(&tokens[24])?,
                parse_f32(&tokens[25])?,
                0.0,
            );
        }
        if graph.add_node(node.kind, node.id, node.name.clone()) == kInvalidNode {
            return Err("duplicate or invalid node id".to_string());
        }
        let node_id = node.id;
        *graph.find_node_mut(node_id).unwrap() = node;
    }

    let line = lines
        .next_non_empty()
        .ok_or_else(|| "missing edge table".to_string())?;
    let tokens = tokenize(&line);
    if tokens.first().map(String::as_str) != Some("edges") || tokens.len() < 2 {
        return Err("expected 'edges <count>'".to_string());
    }
    let edge_count: usize = tokens[1]
        .parse()
        .map_err(|_| "expected 'edges <count>'".to_string())?;
    for _ in 0..edge_count {
        let line = lines
            .next_non_empty()
            .ok_or_else(|| "truncated edge table".to_string())?;
        let tokens = tokenize(&line);
        if tokens.first().map(String::as_str) != Some("edge") || tokens.len() < 5 {
            return Err("malformed edge record".to_string());
        }
        let from: u64 = tokens[1]
            .parse()
            .map_err(|_| "malformed edge record".to_string())?;
        let to_pin: u64 = tokens[4]
            .parse()
            .map_err(|_| "malformed edge record".to_string())?;
        if from == kInvalidNode || !graph.connect_pin(from, to_pin) {
            return Err("edge does not match a node input".to_string());
        }
    }

    let line = lines
        .next_non_empty()
        .ok_or_else(|| "missing output table".to_string())?;
    let tokens = tokenize(&line);
    if tokens.first().map(String::as_str) != Some("outputs")
        || tokens.get(1).map(String::as_str) != Some(OUTPUT_COUNT.to_string().as_str())
    {
        return Err("expected 'outputs 8'".to_string());
    }
    for _ in 0..OUTPUT_COUNT {
        let line = lines
            .next_non_empty()
            .ok_or_else(|| "truncated output table".to_string())?;
        let tokens = tokenize(&line);
        if tokens.first().map(String::as_str) != Some("output") || tokens.len() < 4 {
            return Err("malformed output record".to_string());
        }
        let property_index: u32 = tokens[1]
            .parse()
            .map_err(|_| "malformed output record".to_string())?;
        let node_id: u64 = tokens[2]
            .parse()
            .map_err(|_| "malformed output record".to_string())?;
        let Some(property) = MaterialProperty::from_index(property_index) else {
            return Err("malformed output record".to_string());
        };
        if node_id != kInvalidNode && !graph.set_output(property, node_id) {
            return Err("output references an unknown node".to_string());
        }
    }
    document.graph = graph;

    let line = lines
        .next_non_empty()
        .ok_or_else(|| "missing end marker".to_string())?;
    if line == "end" {
        if version != kMaterialDocumentMinVersion {
            return Err("v2 document has no closure table".to_string());
        }
        return Ok(document);
    }
    let tokens = tokenize(&line);
    if tokens.first().map(String::as_str) != Some("closures") || tokens.len() < 3 {
        return Err("expected 'closures <0..4> <coverage_flag>'".to_string());
    }
    let closure_count: usize = tokens[1]
        .parse()
        .map_err(|_| "expected 'closures <0..4> <coverage_flag>'".to_string())?;
    if closure_count > kMaxClosureCount {
        return Err("expected 'closures <0..4> <coverage_flag>'".to_string());
    }
    document.closures.coverage_mask = tokens[2] != "0";
    document.closures.closure_count = closure_count as u32;
    document.has_closures = closure_count > 0;
    for index in 0..closure_count {
        let line = lines
            .next_non_empty()
            .ok_or_else(|| "truncated closure table".to_string())?;
        let tokens = tokenize(&line);
        if tokens.first().map(String::as_str) != Some("closure") || tokens.len() < 20 {
            return Err("malformed closure record".to_string());
        }
        let ty_raw: u32 = tokens[1]
            .parse()
            .map_err(|_| "malformed closure record".to_string())?;
        let ty = match ty_raw {
            0 => ClosureType::Diffuse,
            1 => ClosureType::Specular,
            2 => ClosureType::Transmission,
            3 => ClosureType::Clearcoat,
            4 => ClosureType::Custom,
            _ => return Err("closure record has an out-of-range type".to_string()),
        };
        let f = |i: usize| parse_f32(&tokens[i]);
        document.closures.closures[index] = MaterialClosure {
            ty,
            weight: f(2)?,
            base_color: Vec3 {
                x: f(3)?,
                y: f(4)?,
                z: f(5)?,
            },
            metallic: f(6)?,
            roughness: f(7)?,
            ior: f(8)?,
            f0: Vec3 {
                x: f(9)?,
                y: f(10)?,
                z: f(11)?,
            },
            normal: Vec3 {
                x: f(12)?,
                y: f(13)?,
                z: f(14)?,
            },
            thickness: f(15)?,
            layer_mask: f(16)?,
            emissive: Vec3 {
                x: f(17)?,
                y: f(18)?,
                z: f(19)?,
            },
        };
    }
    let end = lines
        .next_non_empty()
        .ok_or_else(|| "missing end marker".to_string())?;
    if end != "end" {
        return Err("missing end marker".to_string());
    }
    Ok(document)
}

#[must_use]
pub fn save_lamina_scene_extension(document: &MaterialDocument) -> String {
    serialize_material_document(document, kMaterialDocumentVersion)
}

pub fn load_lamina_scene_extension(text: &str) -> Result<MaterialDocument, String> {
    parse_material_document(text)
}
