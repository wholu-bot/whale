//! CPU evaluator for compiled plans. Ported from `MaterialEval.h/.cpp`.
//! Missing parameters fall back to authored defaults; missing textures read
//! white through the optional sampler.

use std::collections::HashMap;

use crate::compiler::{
    MaterialCompileOptions, MaterialPlan, compile_material, kInvalidInstruction,
};
use crate::graph::{MaterialGraph, NodeKind};
use crate::types::{
    ComponentMask, MASK_CHANNELS, ValueType, Vec2, Vec3, Vec4, convert_value, promote_numeric,
};

#[derive(Clone, Copy, Debug)]
pub struct MaterialSampleInputs {
    pub uv: Vec2,
    pub normal: Vec3,
    pub tangent: Vec3,
    pub world_position: Vec3,
    pub color: Vec4,
    pub view_dir: Vec3,
    pub uv_transform: Vec4,
}

impl Default for MaterialSampleInputs {
    fn default() -> Self {
        Self {
            uv: Vec2 { x: 0.0, y: 0.0 },
            normal: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
            tangent: Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            world_position: Vec3::default(),
            color: Vec4::new(1.0, 1.0, 1.0, 1.0),
            view_dir: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
            uv_transform: Vec4::new(0.0, 0.0, 1.0, 1.0),
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct MaterialCollectionValues {
    pub scalars: HashMap<String, Vec4>,
    pub vectors: HashMap<String, Vec4>,
}

#[derive(Clone, Debug, Default)]
pub struct MaterialParameterValues {
    pub scalars: HashMap<String, Vec4>,
    pub vectors: HashMap<String, Vec4>,
    pub collections: HashMap<u64, MaterialCollectionValues>,
}

#[derive(Clone, Copy, Debug)]
pub struct MaterialSurfaceValue {
    pub base_color: Vec3,
    pub metallic: f32,
    pub roughness: f32,
    pub normal: Vec3,
    pub emissive: Vec3,
    pub opacity: f32,
    pub ambient_occlusion: f32,
    pub world_position_offset: Vec3,
}

impl Default for MaterialSurfaceValue {
    fn default() -> Self {
        Self {
            base_color: Vec3 {
                x: 1.0,
                y: 1.0,
                z: 1.0,
            },
            metallic: 0.0,
            roughness: 1.0,
            normal: Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
            emissive: Vec3::default(),
            opacity: 1.0,
            ambient_occlusion: 1.0,
            world_position_offset: Vec3::default(),
        }
    }
}

fn vec3_of(value: Vec4) -> Vec3 {
    Vec3 {
        x: value.x,
        y: value.y,
        z: value.z,
    }
}

fn normalize3(value: Vec3) -> Vec3 {
    let length_squared = value.x * value.x + value.y * value.y + value.z * value.z;
    if length_squared <= 0.0 {
        return Vec3::default();
    }
    let inverse = 1.0 / length_squared.sqrt();
    Vec3 {
        x: value.x * inverse,
        y: value.y * inverse,
        z: value.z * inverse,
    }
}

fn normalize4(value: Vec4, count: u32) -> Vec4 {
    let length_squared: f32 = (0..count).map(|i| value.component(i).powi(2)).sum();
    if length_squared <= 0.0 {
        return Vec4::default();
    }
    let inverse = 1.0 / length_squared.sqrt();
    let mut out = Vec4::default();
    for index in 0..count {
        out.set_component(index, value.component(index) * inverse);
    }
    out
}

fn mask_value(source: Vec4, from: ValueType, mask: ComponentMask) -> Vec4 {
    let count = mask.component_count();
    let from_count = from.component_count();
    let mut out = Vec4::default();
    for index in 0..count {
        let channel = MASK_CHANNELS[mask as usize][index as usize];
        let component = if from_count == 1 {
            source.x
        } else if channel < from_count {
            source.component(channel)
        } else {
            0.0
        };
        out.set_component(index, component);
    }
    convert_value(out, mask.value_type(), mask.value_type())
}

/// Texture lookup supplied by the caller: name -> linear RGBA sample.
pub type TextureSampler<'a> = dyn Fn(&str, Vec2) -> Vec4 + 'a;

struct Evaluator<'a> {
    plan: &'a MaterialPlan,
    inputs: &'a MaterialSampleInputs,
    sampler: Option<&'a TextureSampler<'a>>,
    values: &'a MaterialParameterValues,
    results: Vec<Vec4>,
}

impl<'a> Evaluator<'a> {
    fn output(&self, index: u32) -> Vec4 {
        if index == kInvalidInstruction {
            Vec4::default()
        } else {
            self.results[index as usize]
        }
    }

    fn type_of(&self, index: u32) -> ValueType {
        if index == kInvalidInstruction {
            ValueType::Scalar
        } else {
            self.plan.instructions[index as usize].ty
        }
    }

    fn layout_default(&self, name: &str) -> Vec4 {
        self.plan
            .layout
            .find_any(name)
            .map(|parameter| parameter.default_value)
            .unwrap_or_default()
    }

    fn parameter_scalar(&self, name: &str) -> Vec4 {
        self.values
            .scalars
            .get(name)
            .copied()
            .unwrap_or_else(|| self.layout_default(name))
    }

    fn parameter_vector(&self, name: &str) -> Vec4 {
        self.values
            .vectors
            .get(name)
            .copied()
            .unwrap_or_else(|| self.layout_default(name))
    }

    fn collection_value(
        &self,
        instruction: &crate::compiler::MaterialInstruction,
        scalar: bool,
    ) -> Vec4 {
        let Some(binding) = self
            .plan
            .collections
            .get(instruction.collection_binding as usize)
        else {
            return Vec4::default();
        };
        let Some(collection) = self.values.collections.get(&binding.id) else {
            return Vec4::default();
        };
        let map = if scalar {
            &collection.scalars
        } else {
            &collection.vectors
        };
        map.get(&instruction.parameter).copied().unwrap_or_default()
    }

    fn evaluate_instruction(&self, index: usize) -> Vec4 {
        let instruction = &self.plan.instructions[index];
        if instruction.folded {
            return instruction.constant;
        }
        let input = |slot: usize| self.results[instruction.inputs[slot] as usize];
        let input_converted = |slot: usize, to: ValueType| {
            convert_value(input(slot), self.type_of(instruction.inputs[slot]), to)
        };
        let ty = instruction.ty;
        match instruction.kind {
            NodeKind::Constant => instruction.constant,
            NodeKind::ScalarParameter => self.parameter_scalar(&instruction.parameter),
            NodeKind::VectorParameter => self.parameter_vector(&instruction.parameter),
            NodeKind::CollectionScalarParameter => self.collection_value(instruction, true),
            NodeKind::CollectionVectorParameter => self.collection_value(instruction, false),
            NodeKind::TextureParameter => Vec4::default(),
            NodeKind::UV => {
                let t = self.inputs.uv_transform;
                Vec4::new(
                    self.inputs.uv.x * t.z + t.x,
                    self.inputs.uv.y * t.w + t.y,
                    0.0,
                    0.0,
                )
            }
            NodeKind::VertexColor => self.inputs.color,
            NodeKind::WorldNormal => {
                let n = normalize3(self.inputs.normal);
                Vec4::new(n.x, n.y, n.z, 0.0)
            }
            NodeKind::WorldPosition => Vec4::from(self.inputs.world_position),
            NodeKind::TextureSample => {
                let uv = input_converted(0, ValueType::Vector2);
                match self.sampler {
                    Some(sampler) => sampler(&instruction.parameter, Vec2 { x: uv.x, y: uv.y }),
                    None => Vec4::new(1.0, 1.0, 1.0, 1.0),
                }
            }
            NodeKind::ComponentMask => mask_value(
                input_converted(0, ty),
                self.type_of(instruction.inputs[0]),
                instruction.mask,
            ),
            NodeKind::Normalize => normalize4(input_converted(0, ty), ty.component_count()),
            NodeKind::Dot => {
                let promoted = promote_numeric(
                    self.type_of(instruction.inputs[0]),
                    self.type_of(instruction.inputs[1]),
                );
                let a = input_converted(0, promoted);
                let b = input_converted(1, promoted);
                let sum: f32 = (0..promoted.component_count())
                    .map(|i| a.component(i) * b.component(i))
                    .sum();
                Vec4::new(sum, 0.0, 0.0, 0.0)
            }
            NodeKind::Cross => {
                let a = input_converted(0, ValueType::Vector3);
                let b = input_converted(1, ValueType::Vector3);
                Vec4::new(
                    a.y * b.z - a.z * b.y,
                    a.z * b.x - a.x * b.z,
                    a.x * b.y - a.y * b.x,
                    0.0,
                )
            }
            NodeKind::Fresnel => {
                let n = normalize3(vec3_of(input_converted(0, ValueType::Vector3)));
                let v = normalize3(self.inputs.view_dir);
                let dot = (n.x * v.x + n.y * v.y + n.z * v.z).clamp(0.0, 1.0);
                Vec4::new((1.0 - dot).powf(instruction.scalar), 0.0, 0.0, 0.0)
            }
            NodeKind::Add
            | NodeKind::Subtract
            | NodeKind::Multiply
            | NodeKind::Divide
            | NodeKind::Min
            | NodeKind::Max
            | NodeKind::Power
            | NodeKind::Lerp
            | NodeKind::Clamp
            | NodeKind::Saturate
            | NodeKind::Abs
            | NodeKind::OneMinus
            | NodeKind::Frac
            | NodeKind::Floor
            | NodeKind::Sin
            | NodeKind::Cos
            | NodeKind::Sqrt => {
                let first = input_converted(0, ty);
                let second = if instruction.inputs[1] == kInvalidInstruction {
                    Vec4::default()
                } else {
                    input_converted(1, ty)
                };
                let mut out = Vec4::default();
                for index in 0..ty.component_count() {
                    let (a, b) = (first.component(index), second.component(index));
                    let value = match instruction.kind {
                        NodeKind::Add => a + b,
                        NodeKind::Subtract => a - b,
                        NodeKind::Multiply => a * b,
                        NodeKind::Divide => {
                            if b == 0.0 {
                                0.0
                            } else {
                                a / b
                            }
                        }
                        NodeKind::Min => a.min(b),
                        NodeKind::Max => a.max(b),
                        NodeKind::Power => a.max(0.0).powf(b),
                        NodeKind::Lerp => {
                            let t = input_converted(2, ty).component(index);
                            a * (1.0 - t) + b * t
                        }
                        NodeKind::Clamp => {
                            let low = input_converted(1, ty).component(index);
                            let high = input_converted(2, ty).component(index);
                            a.clamp(low, high)
                        }
                        NodeKind::Saturate => a.clamp(0.0, 1.0),
                        NodeKind::Abs => a.abs(),
                        NodeKind::OneMinus => 1.0 - a,
                        NodeKind::Frac => a - a.floor(),
                        NodeKind::Floor => a.floor(),
                        NodeKind::Sin => a.sin(),
                        NodeKind::Cos => a.cos(),
                        NodeKind::Sqrt => a.max(0.0).sqrt(),
                        _ => a,
                    };
                    out.set_component(index, value);
                }
                out
            }
            _ => Vec4::default(),
        }
    }

    fn run(&mut self) -> MaterialSurfaceValue {
        for index in 0..self.plan.instructions.len() {
            let value = self.evaluate_instruction(index);
            self.results[index] = value;
        }
        let mut surface = MaterialSurfaceValue::default();
        let outputs = self.plan.outputs;
        let to_vec3 = |index: u32| {
            vec3_of(convert_value(
                self.output(index),
                self.type_of(index),
                ValueType::Vector3,
            ))
        };
        let to_scalar = |index: u32| {
            convert_value(self.output(index), self.type_of(index), ValueType::Scalar).x
        };
        if outputs.base_color != kInvalidInstruction {
            surface.base_color = to_vec3(outputs.base_color);
        }
        if outputs.metallic != kInvalidInstruction {
            surface.metallic = to_scalar(outputs.metallic);
        }
        if outputs.roughness != kInvalidInstruction {
            surface.roughness = to_scalar(outputs.roughness);
        }
        surface.normal = if outputs.normal == kInvalidInstruction {
            normalize3(self.inputs.normal)
        } else {
            to_vec3(outputs.normal)
        };
        if outputs.emissive != kInvalidInstruction {
            surface.emissive = to_vec3(outputs.emissive);
        }
        if outputs.opacity != kInvalidInstruction {
            surface.opacity = to_scalar(outputs.opacity);
        }
        if outputs.ambient_occlusion != kInvalidInstruction {
            surface.ambient_occlusion = to_scalar(outputs.ambient_occlusion);
        }
        if outputs.world_position_offset != kInvalidInstruction {
            surface.world_position_offset = to_vec3(outputs.world_position_offset);
        }
        surface
    }
}

#[must_use]
pub fn evaluate_plan(
    plan: &MaterialPlan,
    inputs: &MaterialSampleInputs,
    sampler: Option<&TextureSampler<'_>>,
    values: &MaterialParameterValues,
) -> MaterialSurfaceValue {
    let mut evaluator = Evaluator {
        plan,
        inputs,
        sampler,
        values,
        results: vec![Vec4::default(); plan.instructions.len()],
    };
    evaluator.run()
}

#[must_use]
pub fn evaluate_material(
    graph: &MaterialGraph,
    options: &MaterialCompileOptions,
    inputs: &MaterialSampleInputs,
    sampler: Option<&TextureSampler<'_>>,
    values: &MaterialParameterValues,
) -> MaterialSurfaceValue {
    let result = compile_material(graph, options);
    if !result.success {
        return MaterialSurfaceValue::default();
    }
    evaluate_plan(&result.plan, inputs, sampler, values)
}
