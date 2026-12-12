//! Material graph data and node-kind table. Ported from
//! `MaterialGraph.h/.cpp`. Nodes are addressed by stable id; edges are keyed
//! by destination pin, so reconnecting an input replaces its previous edge.

use crate::hash::{hash_bool, hash_f32, hash_string, hash_u32, hash_u64, kMaterialHashOffset};
use crate::types::{ComponentMask, ValueType, Vec4};

pub type NodeId = u64;
pub type PinId = u64;

pub const kInvalidNode: NodeId = 0;
pub const kInvalidPin: PinId = 0;
pub const kMaxNodeInputs: u32 = 4;
pub const kPinsPerNode: u64 = 8;

#[must_use]
pub fn make_pin_id(node: NodeId, input_index: u32) -> PinId {
    node.wrapping_mul(kPinsPerNode)
        .wrapping_add(u64::from(input_index))
        .wrapping_add(1)
}

#[must_use]
pub fn pin_node(pin: PinId) -> NodeId {
    if pin == kInvalidPin {
        kInvalidNode
    } else {
        (pin - 1) / kPinsPerNode
    }
}

#[must_use]
pub fn pin_index(pin: PinId) -> u32 {
    if pin == kInvalidPin {
        0
    } else {
        ((pin - 1) % kPinsPerNode) as u32
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum NodeKind {
    Constant = 0,
    ScalarParameter = 1,
    VectorParameter = 2,
    TextureParameter = 3,
    CollectionScalarParameter = 4,
    CollectionVectorParameter = 5,
    UV = 6,
    VertexColor = 7,
    WorldNormal = 8,
    WorldPosition = 9,
    TextureSample = 10,
    Add = 11,
    Subtract = 12,
    Multiply = 13,
    Divide = 14,
    Min = 15,
    Max = 16,
    Lerp = 17,
    Clamp = 18,
    Saturate = 19,
    Abs = 20,
    OneMinus = 21,
    Frac = 22,
    Floor = 23,
    Sin = 24,
    Cos = 25,
    Sqrt = 26,
    Power = 27,
    Dot = 28,
    Normalize = 29,
    Cross = 30,
    ComponentMask = 31,
    StaticSwitch = 32,
    Fresnel = 33,
    Closure = 34,
}

pub const kNodeKindCount: u32 = 35;

#[derive(Clone, Copy, Debug)]
pub struct InputSpec {
    pub name: &'static str,
    pub ty: ValueType,
    pub required: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct NodeKindInfo {
    pub name: &'static str,
    pub output: ValueType,
    pub inputs: &'static [InputSpec],
}

const NONE: &[InputSpec] = &[];
const TEXTURE_SAMPLE: &[InputSpec] = &[
    InputSpec {
        name: "uv",
        ty: ValueType::Vector2,
        required: true,
    },
    InputSpec {
        name: "texture",
        ty: ValueType::Texture,
        required: true,
    },
];
const BINARY: &[InputSpec] = &[
    InputSpec {
        name: "a",
        ty: ValueType::Invalid,
        required: true,
    },
    InputSpec {
        name: "b",
        ty: ValueType::Invalid,
        required: true,
    },
];
const LERP: &[InputSpec] = &[
    InputSpec {
        name: "a",
        ty: ValueType::Invalid,
        required: true,
    },
    InputSpec {
        name: "b",
        ty: ValueType::Invalid,
        required: true,
    },
    InputSpec {
        name: "t",
        ty: ValueType::Invalid,
        required: true,
    },
];
const CLAMP: &[InputSpec] = &[
    InputSpec {
        name: "x",
        ty: ValueType::Invalid,
        required: true,
    },
    InputSpec {
        name: "min",
        ty: ValueType::Invalid,
        required: true,
    },
    InputSpec {
        name: "max",
        ty: ValueType::Invalid,
        required: true,
    },
];
const UNARY: &[InputSpec] = &[InputSpec {
    name: "x",
    ty: ValueType::Invalid,
    required: true,
}];
const CROSS: &[InputSpec] = &[
    InputSpec {
        name: "a",
        ty: ValueType::Vector3,
        required: true,
    },
    InputSpec {
        name: "b",
        ty: ValueType::Vector3,
        required: true,
    },
];
const SWITCH: &[InputSpec] = &[
    InputSpec {
        name: "true_value",
        ty: ValueType::Invalid,
        required: true,
    },
    InputSpec {
        name: "false_value",
        ty: ValueType::Invalid,
        required: true,
    },
];
const FRESNEL: &[InputSpec] = &[InputSpec {
    name: "normal",
    ty: ValueType::Vector3,
    required: true,
}];

const KINDS: [NodeKindInfo; kNodeKindCount as usize] = [
    NodeKindInfo {
        name: "Constant",
        output: ValueType::Invalid,
        inputs: NONE,
    },
    NodeKindInfo {
        name: "ScalarParameter",
        output: ValueType::Scalar,
        inputs: NONE,
    },
    NodeKindInfo {
        name: "VectorParameter",
        output: ValueType::Invalid,
        inputs: NONE,
    },
    NodeKindInfo {
        name: "TextureParameter",
        output: ValueType::Texture,
        inputs: NONE,
    },
    NodeKindInfo {
        name: "CollectionScalarParameter",
        output: ValueType::Scalar,
        inputs: NONE,
    },
    NodeKindInfo {
        name: "CollectionVectorParameter",
        output: ValueType::Vector4,
        inputs: NONE,
    },
    NodeKindInfo {
        name: "UV",
        output: ValueType::Vector2,
        inputs: NONE,
    },
    NodeKindInfo {
        name: "VertexColor",
        output: ValueType::Vector4,
        inputs: NONE,
    },
    NodeKindInfo {
        name: "WorldNormal",
        output: ValueType::Vector3,
        inputs: NONE,
    },
    NodeKindInfo {
        name: "WorldPosition",
        output: ValueType::Vector3,
        inputs: NONE,
    },
    NodeKindInfo {
        name: "TextureSample",
        output: ValueType::Vector4,
        inputs: TEXTURE_SAMPLE,
    },
    NodeKindInfo {
        name: "Add",
        output: ValueType::Invalid,
        inputs: BINARY,
    },
    NodeKindInfo {
        name: "Subtract",
        output: ValueType::Invalid,
        inputs: BINARY,
    },
    NodeKindInfo {
        name: "Multiply",
        output: ValueType::Invalid,
        inputs: BINARY,
    },
    NodeKindInfo {
        name: "Divide",
        output: ValueType::Invalid,
        inputs: BINARY,
    },
    NodeKindInfo {
        name: "Min",
        output: ValueType::Invalid,
        inputs: BINARY,
    },
    NodeKindInfo {
        name: "Max",
        output: ValueType::Invalid,
        inputs: BINARY,
    },
    NodeKindInfo {
        name: "Lerp",
        output: ValueType::Invalid,
        inputs: LERP,
    },
    NodeKindInfo {
        name: "Clamp",
        output: ValueType::Invalid,
        inputs: CLAMP,
    },
    NodeKindInfo {
        name: "Saturate",
        output: ValueType::Invalid,
        inputs: UNARY,
    },
    NodeKindInfo {
        name: "Abs",
        output: ValueType::Invalid,
        inputs: UNARY,
    },
    NodeKindInfo {
        name: "OneMinus",
        output: ValueType::Invalid,
        inputs: UNARY,
    },
    NodeKindInfo {
        name: "Frac",
        output: ValueType::Invalid,
        inputs: UNARY,
    },
    NodeKindInfo {
        name: "Floor",
        output: ValueType::Invalid,
        inputs: UNARY,
    },
    NodeKindInfo {
        name: "Sin",
        output: ValueType::Invalid,
        inputs: UNARY,
    },
    NodeKindInfo {
        name: "Cos",
        output: ValueType::Invalid,
        inputs: UNARY,
    },
    NodeKindInfo {
        name: "Sqrt",
        output: ValueType::Invalid,
        inputs: UNARY,
    },
    NodeKindInfo {
        name: "Power",
        output: ValueType::Invalid,
        inputs: BINARY,
    },
    NodeKindInfo {
        name: "Dot",
        output: ValueType::Scalar,
        inputs: BINARY,
    },
    NodeKindInfo {
        name: "Normalize",
        output: ValueType::Invalid,
        inputs: UNARY,
    },
    NodeKindInfo {
        name: "Cross",
        output: ValueType::Vector3,
        inputs: CROSS,
    },
    NodeKindInfo {
        name: "ComponentMask",
        output: ValueType::Invalid,
        inputs: UNARY,
    },
    NodeKindInfo {
        name: "StaticSwitch",
        output: ValueType::Invalid,
        inputs: SWITCH,
    },
    NodeKindInfo {
        name: "Fresnel",
        output: ValueType::Scalar,
        inputs: FRESNEL,
    },
    NodeKindInfo {
        name: "Closure",
        output: ValueType::Invalid,
        inputs: NONE,
    },
];

#[must_use]
pub fn node_kind_info(kind: NodeKind) -> NodeKindInfo {
    KINDS[kind as usize]
}

#[must_use]
pub fn node_input_index(kind: NodeKind, name: &str) -> u32 {
    let info = node_kind_info(kind);
    info.inputs
        .iter()
        .position(|input| input.name == name)
        .map_or(kMaxNodeInputs, |index| index as u32)
}

#[derive(Clone, Debug)]
pub struct Node {
    pub id: NodeId,
    pub kind: NodeKind,
    pub name: String,
    pub value: Vec4,
    pub value_type: ValueType,
    pub mask: ComponentMask,
    pub scalar: f32,
    pub boolean: bool,
    pub collection_id: u64,
    pub closure_type: u32,
    pub closure_flags: u32,
    pub closure_params: Vec4,
    pub closure_f0: Vec4,
    pub closure_normal: Vec4,
}

impl Default for Node {
    fn default() -> Self {
        Self {
            id: kInvalidNode,
            kind: NodeKind::Constant,
            name: String::new(),
            value: Vec4::default(),
            value_type: ValueType::Vector4,
            mask: ComponentMask::RGBA,
            scalar: 5.0,
            boolean: false,
            collection_id: 0,
            closure_type: 0,
            closure_flags: 0,
            closure_params: Vec4::new(0.0, 0.5, 1.5, 1.0),
            closure_f0: Vec4::new(0.04, 0.04, 0.04, 0.0),
            closure_normal: Vec4::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Edge {
    pub from: NodeId,
    pub from_output: u32,
    pub to: NodeId,
    pub to_pin: PinId,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaterialProperty {
    BaseColor = 0,
    Metallic = 1,
    Roughness = 2,
    Normal = 3,
    Emissive = 4,
    Opacity = 5,
    AmbientOcclusion = 6,
    WorldPositionOffset = 7,
}

pub const kMaterialPropertyCount: u32 = 8;

impl MaterialProperty {
    #[must_use]
    pub fn from_index(index: u32) -> Option<Self> {
        Some(match index {
            0 => Self::BaseColor,
            1 => Self::Metallic,
            2 => Self::Roughness,
            3 => Self::Normal,
            4 => Self::Emissive,
            5 => Self::Opacity,
            6 => Self::AmbientOcclusion,
            7 => Self::WorldPositionOffset,
            _ => return None,
        })
    }

    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::BaseColor => "base_color",
            Self::Metallic => "metallic",
            Self::Roughness => "roughness",
            Self::Normal => "normal",
            Self::Emissive => "emissive",
            Self::Opacity => "opacity",
            Self::AmbientOcclusion => "ambient_occlusion",
            Self::WorldPositionOffset => "world_position_offset",
        }
    }

    #[must_use]
    pub fn expected_type(self) -> ValueType {
        match self {
            Self::BaseColor | Self::Normal | Self::Emissive | Self::WorldPositionOffset => {
                ValueType::Vector3
            }
            Self::Metallic | Self::Roughness | Self::Opacity | Self::AmbientOcclusion => {
                ValueType::Scalar
            }
        }
    }

    #[must_use]
    pub fn parse(name: &str) -> Option<Self> {
        (0..kMaterialPropertyCount)
            .filter_map(Self::from_index)
            .find(|property| property.name() == name)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OutputConnection {
    pub node: NodeId,
    pub output: u32,
}

impl OutputConnection {
    #[must_use]
    pub fn connected(self) -> bool {
        self.node != kInvalidNode
    }
}

#[derive(Clone, Debug, Default)]
pub struct MaterialGraph {
    nodes: Vec<Node>,
    edges: Vec<Edge>,
    outputs: [OutputConnection; kMaterialPropertyCount as usize],
    next_id: NodeId,
}

impl MaterialGraph {
    #[must_use]
    pub fn new() -> Self {
        Self {
            next_id: 1,
            ..Self::default()
        }
    }

    pub fn add_node(&mut self, kind: NodeKind, id: NodeId, name: impl Into<String>) -> NodeId {
        if id == kInvalidNode || id >= (1u64 << 61) || self.find_node(id).is_some() {
            return kInvalidNode;
        }
        let node = Node {
            id,
            kind,
            name: name.into(),
            ..Node::default()
        };
        self.nodes.push(node);
        if id >= self.next_id {
            self.next_id = id + 1;
        }
        id
    }

    pub fn add_node_auto(&mut self, kind: NodeKind, name: impl Into<String>) -> NodeId {
        let mut id = self.next_id;
        if id == kInvalidNode {
            id = 1;
        }
        while self.find_node(id).is_some() {
            id += 1;
        }
        let result = self.add_node(kind, id, name);
        if result != kInvalidNode {
            self.next_id = result + 1;
        }
        result
    }

    pub fn remove_node(&mut self, id: NodeId) -> bool {
        let Some(position) = self.nodes.iter().position(|node| node.id == id) else {
            return false;
        };
        self.nodes.remove(position);
        self.edges.retain(|edge| edge.from != id && edge.to != id);
        for output in &mut self.outputs {
            if output.node == id {
                *output = OutputConnection::default();
            }
        }
        true
    }

    #[must_use]
    pub fn find_node(&self, id: NodeId) -> Option<&Node> {
        self.nodes.iter().find(|node| node.id == id)
    }

    #[must_use]
    pub fn find_node_mut(&mut self, id: NodeId) -> Option<&mut Node> {
        self.nodes.iter_mut().find(|node| node.id == id)
    }

    #[must_use]
    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }

    #[must_use]
    pub fn edges(&self) -> &[Edge] {
        &self.edges
    }

    pub fn connect(&mut self, from: NodeId, to: NodeId, input_name: &str) -> bool {
        let Some(target) = self.find_node(to) else {
            return false;
        };
        let index = node_input_index(target.kind, input_name);
        if index >= kMaxNodeInputs {
            return false;
        }
        self.connect_pin(from, make_pin_id(to, index))
    }

    pub fn connect_pin(&mut self, from: NodeId, to_pin: PinId) -> bool {
        if to_pin == kInvalidPin || self.find_node(from).is_none() {
            return false;
        }
        let target_id = pin_node(to_pin);
        let Some(target) = self.find_node(target_id).cloned_kind() else {
            return false;
        };
        if pin_index(to_pin) >= target.inputs.len() as u32 {
            return false;
        }
        self.disconnect_pin(to_pin);
        self.edges.push(Edge {
            from,
            from_output: 0,
            to: target_id,
            to_pin,
        });
        true
    }

    pub fn disconnect_pin(&mut self, to_pin: PinId) -> bool {
        let before = self.edges.len();
        self.edges.retain(|edge| edge.to_pin != to_pin);
        self.edges.len() != before
    }

    pub fn disconnect(&mut self, to: NodeId, input_name: &str) -> bool {
        let Some(target) = self.find_node(to) else {
            return false;
        };
        let index = node_input_index(target.kind, input_name);
        if index >= kMaxNodeInputs {
            return false;
        }
        self.disconnect_pin(make_pin_id(to, index))
    }

    #[must_use]
    pub fn input_edge(&self, to_pin: PinId) -> Option<&Edge> {
        self.edges.iter().find(|edge| edge.to_pin == to_pin)
    }

    #[must_use]
    pub fn input_edge_named(&self, to: NodeId, input_name: &str) -> Option<&Edge> {
        let target = self.find_node(to)?;
        let index = node_input_index(target.kind, input_name);
        if index >= kMaxNodeInputs {
            return None;
        }
        self.input_edge(make_pin_id(to, index))
    }

    pub fn set_output(&mut self, property: MaterialProperty, node: NodeId) -> bool {
        if self.find_node(node).is_none() {
            return false;
        }
        self.outputs[property as usize] = OutputConnection { node, output: 0 };
        true
    }

    pub fn clear_output(&mut self, property: MaterialProperty) {
        self.outputs[property as usize] = OutputConnection::default();
    }

    pub fn clear_outputs(&mut self) {
        self.outputs = [OutputConnection::default(); kMaterialPropertyCount as usize];
    }

    #[must_use]
    pub fn output(&self, property: MaterialProperty) -> OutputConnection {
        self.outputs[property as usize]
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    pub fn clear(&mut self) {
        self.nodes.clear();
        self.edges.clear();
        self.clear_outputs();
        self.next_id = 1;
    }

    /// Canonical hash over nodes/edges/outputs. Insertion order never
    /// affects the result; closure nodes are excluded from the surface hash.
    #[must_use]
    pub fn graph_hash(&self) -> u64 {
        let mut hash = hash_string(kMaterialHashOffset, "whale.material.graph.v1");
        let mut ordered: Vec<&Node> = self
            .nodes
            .iter()
            .filter(|node| node.kind != NodeKind::Closure)
            .collect();
        ordered.sort_by_key(|node| node.id);
        hash = hash_u64(hash, ordered.len() as u64);
        for node in ordered {
            hash = hash_u64(hash, node.id);
            hash = hash_u32(hash, node.kind as u32);
            hash = hash_string(hash, &node.name);
            hash = hash_u32(hash, node.value_type as u32);
            hash = hash_f32(hash, node.value.x);
            hash = hash_f32(hash, node.value.y);
            hash = hash_f32(hash, node.value.z);
            hash = hash_f32(hash, node.value.w);
            hash = hash_u32(hash, node.mask as u32);
            hash = hash_f32(hash, node.scalar);
            hash = hash_bool(hash, node.boolean);
            hash = hash_u64(hash, node.collection_id);
        }
        let mut edges = self.edges.clone();
        edges.sort_by_key(|edge| (edge.to, edge.to_pin, edge.from, edge.from_output));
        hash = hash_u64(hash, edges.len() as u64);
        for edge in edges {
            hash = hash_u64(hash, edge.from);
            hash = hash_u32(hash, edge.from_output);
            hash = hash_u64(hash, edge.to);
            hash = hash_u64(hash, edge.to_pin);
        }
        for output in self.outputs {
            hash = hash_u64(hash, output.node);
            hash = hash_u32(hash, output.output);
        }
        hash
    }
}

trait ClonedKind {
    fn cloned_kind(&self) -> Option<NodeKindInfo>;
}

impl ClonedKind for Option<&Node> {
    fn cloned_kind(&self) -> Option<NodeKindInfo> {
        self.map(|node| node_kind_info(node.kind))
    }
}
