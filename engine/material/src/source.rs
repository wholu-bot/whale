//! GLSL/HLSL source emission for a compiled plan. Ported from
//! `SourceEmitter` in `MaterialCompiler.cpp`.

use crate::compiler::{
    MaterialCompileOptions, MaterialInstruction, MaterialPlan, MaterialStage, MaterialTarget,
    collection_identifier, format_float, kMaterialCompilerVersion, sampler_identifier,
    texture_identifier,
};
use crate::graph::{MaterialProperty, NodeKind, node_kind_info};
use crate::types::{ComponentMask, MASK_CHANNELS, ValueType, Vec4, convert_value, promote_numeric};

pub fn emit_material_source(plan: &MaterialPlan, options: &MaterialCompileOptions) -> String {
    let emitter = Emitter { plan, options };
    if options.target == MaterialTarget::Glsl {
        emitter.emit_glsl()
    } else {
        emitter.emit_hlsl()
    }
}

struct Emitter<'a> {
    plan: &'a MaterialPlan,
    options: &'a MaterialCompileOptions,
}

impl<'a> Emitter<'a> {
    fn glsl(&self) -> bool {
        self.options.target == MaterialTarget::Glsl
    }

    fn type_name(&self, ty: ValueType) -> &'static str {
        match ty {
            ValueType::Scalar => "float",
            ValueType::Vector2 => {
                if self.glsl() {
                    "vec2"
                } else {
                    "float2"
                }
            }
            ValueType::Vector3 => {
                if self.glsl() {
                    "vec3"
                } else {
                    "float3"
                }
            }
            ValueType::Vector4 => {
                if self.glsl() {
                    "vec4"
                } else {
                    "float4"
                }
            }
            ValueType::Bool => "bool",
            _ => "float",
        }
    }

    fn literal(&self, value: Vec4, ty: ValueType) -> String {
        let count = ty.component_count();
        if count <= 1 {
            return format_float(value.x);
        }
        let parts: Vec<String> = (0..count)
            .map(|i| format_float(value.component(i)))
            .collect();
        format!("{}({})", self.type_name(ty), parts.join(", "))
    }

    fn zero(&self, ty: ValueType) -> String {
        self.literal(Vec4::default(), ty)
    }

    fn one(&self, ty: ValueType) -> String {
        self.literal(Vec4::new(1.0, 1.0, 1.0, 1.0), ty)
    }

    fn coerce(&self, expression: &str, from: ValueType, to: ValueType) -> String {
        if from == to || to == ValueType::Invalid || !from.is_numeric() || !to.is_numeric() {
            return expression.to_string();
        }
        let from_count = from.component_count();
        let to_count = to.component_count();
        if from_count == 1 {
            if to_count == 1 {
                return expression.to_string();
            }
            if self.glsl() {
                return format!("{}({expression})", self.type_name(to));
            }
            let parts: Vec<&str> = vec![expression; to_count as usize];
            return format!("{}({})", self.type_name(to), parts.join(", "));
        }
        if to_count < from_count {
            let swizzle = &["", ".x", ".xy", ".xyz", ""][to_count as usize];
            return format!("{expression}{swizzle}");
        }
        if to_count == from_count {
            return expression.to_string();
        }
        let mut text = format!("{}({expression}", self.type_name(to));
        for _ in from_count..to_count {
            text += ", 0.0";
        }
        text.push(')');
        text
    }

    fn swizzle(&self, expression: &str, from: ValueType, mask: ComponentMask) -> String {
        if mask == ComponentMask::RGBA && from == ValueType::Vector4 {
            return expression.to_string();
        }
        let count = mask.component_count();
        let result_type = mask.value_type();
        let from_count = from.component_count();
        if from_count == 1 {
            if count == 1 {
                return expression.to_string();
            }
            let parts: Vec<&str> = vec![expression; count as usize];
            return format!("{}({})", self.type_name(result_type), parts.join(", "));
        }
        const COMPONENT: [&str; 4] = [".x", ".y", ".z", ".w"];
        let channels = MASK_CHANNELS[mask as usize];
        let mut text = if count > 1 {
            format!("{}(", self.type_name(result_type))
        } else {
            String::new()
        };
        for index in 0..count {
            if index != 0 {
                text.push_str(", ");
            }
            let channel = channels[index as usize];
            if channel < from_count {
                text += &format!("{expression}{}", COMPONENT[channel as usize]);
            } else {
                text += "0.0";
            }
        }
        if count > 1 {
            text.push(')');
        }
        text
    }

    fn scalar_parameter_expr(&self, slot: u32) -> String {
        const COMPONENT: [&str; 4] = [".x", ".y", ".z", ".w"];
        let array = if self.glsl() {
            "material.scalar_params"
        } else {
            "scalar_params"
        };
        format!("{array}[{}]{}", slot / 4, COMPONENT[(slot % 4) as usize])
    }

    fn vector_parameter_expr(&self, slot: u32) -> String {
        let array = if self.glsl() {
            "material.vector_params"
        } else {
            "vector_params"
        };
        format!("{array}[{slot}]")
    }

    fn uv_transform_expr(&self) -> &'static str {
        if self.glsl() {
            "material.uv_transform"
        } else {
            "uv_transform"
        }
    }

    fn collection_expr(&self, instruction: &MaterialInstruction, scalar: bool) -> String {
        let binding = &self.plan.collections[instruction.collection_binding as usize];
        const COMPONENT: [&str; 4] = [".x", ".y", ".z", ".w"];
        if scalar {
            let array = if self.glsl() {
                format!("{}.scalars", binding.identifier)
            } else {
                format!("{}_scalars", binding.identifier)
            };
            format!(
                "{array}[{}]{}",
                instruction.collection_slot / 4,
                COMPONENT[(instruction.collection_slot % 4) as usize]
            )
        } else {
            let array = if self.glsl() {
                format!("{}.vectors", binding.identifier)
            } else {
                format!("{}_vectors", binding.identifier)
            };
            format!("{array}[{}]", instruction.collection_slot)
        }
    }

    fn rhs(&self, instruction: &MaterialInstruction) -> String {
        let glsl = self.glsl();
        if instruction.folded {
            return self.literal(instruction.constant, instruction.ty);
        }
        let input = |index: usize| format!("v{}", instruction.inputs[index]);
        let input_type =
            |index: usize| self.plan.instructions[instruction.inputs[index] as usize].ty;
        let coerced =
            |index: usize, to: ValueType| self.coerce(&input(index), input_type(index), to);
        let ty = instruction.ty;
        match instruction.kind {
            NodeKind::Constant => self.literal(instruction.constant, ty),
            NodeKind::ScalarParameter => self.scalar_parameter_expr(instruction.parameter_slot),
            NodeKind::VectorParameter => self.vector_parameter_expr(instruction.parameter_slot),
            NodeKind::CollectionScalarParameter => self.collection_expr(instruction, true),
            NodeKind::CollectionVectorParameter => self.collection_expr(instruction, false),
            NodeKind::UV => format!("whale_transform_uv(i.uv0, {})", self.uv_transform_expr()),
            NodeKind::VertexColor => "i.color".to_string(),
            NodeKind::WorldNormal => "normalize(i.normal)".to_string(),
            NodeKind::WorldPosition => "i.world_position".to_string(),
            NodeKind::TextureSample => {
                let texture = texture_identifier(&instruction.parameter, instruction.texture_slot);
                let uv = coerced(0, ValueType::Vector2);
                if glsl {
                    format!("texture({texture}, {uv})")
                } else {
                    format!(
                        "{texture}.Sample({}, {uv})",
                        sampler_identifier(&instruction.parameter, instruction.texture_slot)
                    )
                }
            }
            NodeKind::Add => format!("({} + {})", coerced(0, ty), coerced(1, ty)),
            NodeKind::Subtract => format!("({} - {})", coerced(0, ty), coerced(1, ty)),
            NodeKind::Multiply => format!("({} * {})", coerced(0, ty), coerced(1, ty)),
            NodeKind::Divide => format!("({} / {})", coerced(0, ty), coerced(1, ty)),
            NodeKind::Min => format!("min({}, {})", coerced(0, ty), coerced(1, ty)),
            NodeKind::Max => format!("max({}, {})", coerced(0, ty), coerced(1, ty)),
            NodeKind::Lerp => {
                let func = if glsl { "mix" } else { "lerp" };
                format!(
                    "{func}({}, {}, {})",
                    coerced(0, ty),
                    coerced(1, ty),
                    coerced(2, ty)
                )
            }
            NodeKind::Clamp => format!(
                "clamp({}, {}, {})",
                coerced(0, ty),
                coerced(1, ty),
                coerced(2, ty)
            ),
            NodeKind::Saturate => format!("clamp({}, 0.0, 1.0)", input(0)),
            NodeKind::Abs => format!("abs({})", input(0)),
            NodeKind::OneMinus => format!("({} - {})", self.one(ty), input(0)),
            NodeKind::Frac => format!("{}({})", if glsl { "fract" } else { "frac" }, input(0)),
            NodeKind::Floor => format!("floor({})", input(0)),
            NodeKind::Sin => format!("sin({})", input(0)),
            NodeKind::Cos => format!("cos({})", input(0)),
            NodeKind::Sqrt => format!("sqrt({})", input(0)),
            NodeKind::Power => format!("pow({}, {})", coerced(0, ty), coerced(1, ty)),
            NodeKind::Dot => {
                let promoted = promote_numeric(input_type(0), input_type(1));
                if promoted.component_count() == 1 {
                    format!(
                        "({} * {})",
                        coerced(0, ValueType::Scalar),
                        coerced(1, ValueType::Scalar)
                    )
                } else {
                    format!("dot({}, {})", coerced(0, promoted), coerced(1, promoted))
                }
            }
            NodeKind::Normalize => format!("normalize({})", input(0)),
            NodeKind::Cross => format!("cross({}, {})", input(0), input(1)),
            NodeKind::ComponentMask => self.swizzle(&input(0), input_type(0), instruction.mask),
            NodeKind::StaticSwitch => input(0),
            NodeKind::Fresnel => format!(
                "pow(1.0 - clamp(dot(normalize({}), normalize(i.view_dir)), 0.0, 1.0), {})",
                input(0),
                format_float(instruction.scalar)
            ),
            _ => self.zero(ty),
        }
    }

    fn append_parameters(&self, out: &mut String) {
        let scalar_storage = self.plan.layout.scalar_vec4_storage();
        let vector_storage = self.plan.layout.vectors.len().max(1);
        if self.glsl() {
            out.push_str("layout(std140, set = 1, binding = 0) uniform MaterialParameters {\n");
            for field in [
                "base_color",
                "emissive",
                "params",
                "toon_skin_tint",
                "uv_transform",
            ] {
                out.push_str(&format!("    vec4 {field};\n"));
            }
            out.push_str(
                "    float alpha_cutoff;\n    float _material_pad0;\n    float _material_pad1;\n",
            );
            out.push_str(&format!("    vec4 scalar_params[{scalar_storage}];\n"));
            out.push_str(&format!("    vec4 vector_params[{vector_storage}];\n"));
            out.push_str("} material;\n\n");
        } else {
            out.push_str("cbuffer MaterialParameters : register(b0) {\n");
            for field in [
                "base_color",
                "emissive",
                "params",
                "toon_skin_tint",
                "uv_transform",
            ] {
                out.push_str(&format!("    float4 {field};\n"));
            }
            out.push_str(
                "    float alpha_cutoff;\n    float _material_pad0;\n    float _material_pad1;\n",
            );
            out.push_str(&format!("    float4 scalar_params[{scalar_storage}];\n"));
            out.push_str(&format!("    float4 vector_params[{vector_storage}];\n"));
            out.push_str("};\n\n");
        }
        for texture in &self.plan.layout.textures {
            let name = texture_identifier(&texture.name, texture.slot);
            if self.glsl() {
                out.push_str(&format!(
                    "layout(set = 1, binding = {}) uniform sampler2D {name};\n",
                    texture.binding
                ));
            } else {
                out.push_str(&format!(
                    "Texture2D<float4> {name} : register(t{});\n",
                    texture.slot
                ));
                out.push_str(&format!(
                    "SamplerState {} : register(s{});\n",
                    sampler_identifier(&texture.name, texture.slot),
                    texture.slot
                ));
            }
        }
        if !self.plan.layout.textures.is_empty() {
            out.push('\n');
        }
        for binding in &self.plan.collections {
            let scalar_storage = if binding.layout.scalar_vector_count == 0 {
                1
            } else {
                binding.layout.scalar_vector_count
            };
            let vector_storage = if binding.layout.vector_count == 0 {
                1
            } else {
                binding.layout.vector_count
            };
            if self.glsl() {
                out.push_str(&format!(
                    "layout(std140, set = 2, binding = {}) uniform CollectionBlock_{} {{\n",
                    binding.slot, binding.slot
                ));
                out.push_str(&format!("    vec4 scalars[{scalar_storage}];\n"));
                out.push_str(&format!("    vec4 vectors[{vector_storage}];\n"));
                out.push_str(&format!("}} {};\n\n", binding.identifier));
            } else {
                out.push_str(&format!(
                    "cbuffer CollectionBlock_{} : register(b{}) {{\n",
                    binding.slot,
                    binding.slot + 1
                ));
                out.push_str(&format!(
                    "    float4 {}_scalars[{scalar_storage}];\n",
                    binding.identifier
                ));
                out.push_str(&format!(
                    "    float4 {}_vectors[{vector_storage}];\n",
                    binding.identifier
                ));
                out.push_str("};\n\n");
            }
        }
    }

    fn instruction_declarations(&self) -> String {
        let mut out = String::new();
        for (index, instruction) in self.plan.instructions.iter().enumerate() {
            if instruction.ty == ValueType::Texture {
                continue;
            }
            if self.options.debug_comments {
                out.push_str(&format!(
                    "    // node {} {}\n",
                    instruction.node,
                    node_kind_info(instruction.kind).name
                ));
            }
            out.push_str(&format!(
                "    {} v{index} = {};",
                self.type_name(instruction.ty),
                self.rhs(instruction)
            ));
            if instruction.folded {
                out += " // folded";
            }
            out.push('\n');
        }
        if !out.is_empty() {
            out.push('\n');
        }
        out
    }

    fn surface_assignments(&self) -> String {
        let mut out = String::new();
        let assign = |field: &str,
                      property: MaterialProperty,
                      to: ValueType,
                      fallback: String,
                      out: &mut String| {
            let index = self.plan.outputs.at(property);
            if index == crate::compiler::kInvalidInstruction {
                out.push_str(&format!("    s.{field} = {fallback};\n"));
                return;
            }
            let instruction = &self.plan.instructions[index as usize];
            out.push_str(&format!(
                "    s.{field} = {};\n",
                self.coerce(&format!("v{index}"), instruction.ty, to)
            ));
        };
        if self.options.stage == MaterialStage::Vertex {
            assign(
                "world_position_offset",
                MaterialProperty::WorldPositionOffset,
                ValueType::Vector3,
                self.literal(Vec4::default(), ValueType::Vector3),
                &mut out,
            );
            return out;
        }
        assign(
            "base_color",
            MaterialProperty::BaseColor,
            ValueType::Vector3,
            self.literal(Vec4::new(1.0, 1.0, 1.0, 1.0), ValueType::Vector3),
            &mut out,
        );
        assign(
            "metallic",
            MaterialProperty::Metallic,
            ValueType::Scalar,
            "0.0".into(),
            &mut out,
        );
        assign(
            "roughness",
            MaterialProperty::Roughness,
            ValueType::Scalar,
            "1.0".into(),
            &mut out,
        );
        assign(
            "normal",
            MaterialProperty::Normal,
            ValueType::Vector3,
            "normalize(i.normal)".into(),
            &mut out,
        );
        assign(
            "emissive",
            MaterialProperty::Emissive,
            ValueType::Vector3,
            self.literal(Vec4::default(), ValueType::Vector3),
            &mut out,
        );
        assign(
            "opacity",
            MaterialProperty::Opacity,
            ValueType::Scalar,
            "1.0".into(),
            &mut out,
        );
        assign(
            "ambient_occlusion",
            MaterialProperty::AmbientOcclusion,
            ValueType::Scalar,
            "1.0".into(),
            &mut out,
        );
        assign(
            "world_position_offset",
            MaterialProperty::WorldPositionOffset,
            ValueType::Vector3,
            self.literal(Vec4::default(), ValueType::Vector3),
            &mut out,
        );
        out
    }

    fn header_comment(&self) -> String {
        format!(
            "// Generated by whale material compiler v{kMaterialCompilerVersion}. Do not edit.\n// graph={} source={} permutation={} stage={}\n\n",
            self.plan.graph_hash,
            self.plan.source_hash,
            self.plan.permutation.value,
            if self.options.stage == MaterialStage::Fragment {
                "fragment"
            } else {
                "vertex"
            }
        )
    }

    fn emit_glsl(&self) -> String {
        let fragment = self.options.stage == MaterialStage::Fragment;
        let mut out = "#version 450\n".to_string();
        out += &self.header_comment();
        self.append_parameters(&mut out);
        out.push_str("struct MaterialVertexInputs {\n    vec2 uv0;\n    vec3 normal;\n    vec3 tangent;\n    vec3 world_position;\n    vec4 color;\n    vec3 view_dir;\n};\n\n");
        if fragment {
            out.push_str("struct MaterialSurface {\n    vec3 base_color;\n    float metallic;\n    float roughness;\n    vec3 normal;\n    vec3 emissive;\n    float opacity;\n    float ambient_occlusion;\n    vec3 world_position_offset;\n};\n\n");
        } else {
            out.push_str("struct MaterialVertexOutput {\n    vec3 world_position_offset;\n};\n\n");
        }
        out.push_str("vec2 whale_transform_uv(vec2 uv, vec4 transform) {\n    return uv * transform.zw + transform.xy;\n}\n\n");
        if fragment {
            out.push_str("MaterialSurface whale_evaluate_material(MaterialVertexInputs i) {\n    MaterialSurface s;\n");
        } else {
            out.push_str("MaterialVertexOutput whale_evaluate_material(MaterialVertexInputs i) {\n    MaterialVertexOutput s;\n");
        }
        out += &self.instruction_declarations();
        out += &self.surface_assignments();
        out.push_str("    return s;\n}\n\n");
        out.push_str("layout(location = 0) in vec2 v_uv0;\nlayout(location = 1) in vec3 v_normal;\nlayout(location = 2) in vec3 v_tangent;\nlayout(location = 3) in vec3 v_world_position;\nlayout(location = 4) in vec4 v_color;\nlayout(location = 5) in vec3 v_view_dir;\n");
        if fragment {
            out.push_str("layout(location = 0) out vec4 out_color;\n\n");
        }
        out.push_str("void main() {\n    MaterialVertexInputs i;\n    i.uv0 = v_uv0;\n    i.normal = v_normal;\n    i.tangent = v_tangent;\n    i.world_position = v_world_position;\n    i.color = v_color;\n    i.view_dir = v_view_dir;\n");
        if fragment {
            out.push_str("    MaterialSurface s = whale_evaluate_material(i);\n    vec3 lit = s.base_color * s.ambient_occlusion + s.emissive;\n    out_color = vec4(lit, s.opacity);\n");
        } else {
            out.push_str("    MaterialVertexOutput o = whale_evaluate_material(i);\n    vec3 position = vec3(0.0) + o.world_position_offset;\n    gl_Position = vec4(position, 1.0);\n");
        }
        out.push_str("}\n");
        out
    }

    fn emit_hlsl(&self) -> String {
        let fragment = self.options.stage == MaterialStage::Fragment;
        let mut out = self.header_comment();
        self.append_parameters(&mut out);
        out.push_str("struct MaterialVertexInputs {\n    float2 uv0;\n    float3 normal;\n    float3 tangent;\n    float3 world_position;\n    float4 color;\n    float3 view_dir;\n};\n\n");
        if fragment {
            out.push_str("struct MaterialSurface {\n    float3 base_color;\n    float metallic;\n    float roughness;\n    float3 normal;\n    float3 emissive;\n    float opacity;\n    float ambient_occlusion;\n    float3 world_position_offset;\n};\n\n");
        } else {
            out.push_str(
                "struct MaterialVertexOutput {\n    float3 world_position_offset;\n};\n\n",
            );
        }
        out.push_str("float2 whale_transform_uv(float2 uv, float4 transform) {\n    return uv * transform.zw + transform.xy;\n}\n\n");
        if fragment {
            out.push_str("MaterialSurface whale_evaluate_material(MaterialVertexInputs i) {\n    MaterialSurface s;\n");
        } else {
            out.push_str("MaterialVertexOutput whale_evaluate_material(MaterialVertexInputs i) {\n    MaterialVertexOutput s;\n");
        }
        out += &self.instruction_declarations();
        out += &self.surface_assignments();
        out.push_str("    return s;\n}\n\n");
        out.push_str("struct MaterialStageInput {\n    float2 uv0 : TEXCOORD0;\n    float3 normal : TEXCOORD1;\n    float3 tangent : TEXCOORD2;\n    float3 world_position : TEXCOORD3;\n    float4 color : COLOR0;\n    float3 view_dir : TEXCOORD4;\n};\n\n");
        if fragment {
            out.push_str("float4 main(MaterialStageInput input) : SV_Target {\n");
        } else {
            out.push_str("float4 main(MaterialStageInput input) : SV_Position {\n");
        }
        out.push_str("    MaterialVertexInputs i;\n    i.uv0 = input.uv0;\n    i.normal = input.normal;\n    i.tangent = input.tangent;\n    i.world_position = input.world_position;\n    i.color = input.color;\n    i.view_dir = input.view_dir;\n");
        if fragment {
            out.push_str("    MaterialSurface s = whale_evaluate_material(i);\n    float3 lit = s.base_color * s.ambient_occlusion + s.emissive;\n    return float4(lit, s.opacity);\n");
        } else {
            out.push_str("    MaterialVertexOutput o = whale_evaluate_material(i);\n    float3 position = float3(0.0, 0.0, 0.0) + o.world_position_offset;\n    return float4(position, 1.0);\n");
        }
        out.push_str("}\n");
        out
    }
}

// Re-exported for eval/tests that need the same conversion rule.
pub fn convert(value: Vec4, from: ValueType, to: ValueType) -> Vec4 {
    convert_value(value, from, to)
}

#[allow(dead_code)]
fn _unused(_: &str) {
    let _ = collection_identifier(0);
}
