//! Lamina closure authoring model and graph-node bridge. Ported from
//! `ClosureModel.h/.cpp` and `MaterialClosureGraph.cpp`.
//!
//! Combine contract (from the C++ header): raw weights saturate, never boost
//! past 1 in aggregate, and clearcoat Fresnel energy shadows the layers below.

use crate::graph::{MaterialGraph, Node, NodeKind};
use crate::types::Vec3;

pub const kMaxClosureCount: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum ClosureType {
    Diffuse = 0,
    Specular = 1,
    Transmission = 2,
    Clearcoat = 3,
    Custom = 4,
}

impl ClosureType {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Diffuse => "diffuse",
            Self::Specular => "specular",
            Self::Transmission => "transmission",
            Self::Clearcoat => "clearcoat",
            Self::Custom => "custom",
        }
    }

    #[must_use]
    pub fn parse(name: &str) -> Option<Self> {
        Some(match name {
            "diffuse" => Self::Diffuse,
            "specular" => Self::Specular,
            "transmission" => Self::Transmission,
            "clearcoat" => Self::Clearcoat,
            "custom" => Self::Custom,
            _ => return None,
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct MaterialClosure {
    pub ty: ClosureType,
    pub weight: f32,
    pub base_color: Vec3,
    pub metallic: f32,
    pub roughness: f32,
    pub ior: f32,
    pub f0: Vec3,
    pub normal: Vec3,
    pub thickness: f32,
    pub layer_mask: f32,
    pub emissive: Vec3,
}

impl Default for MaterialClosure {
    fn default() -> Self {
        Self {
            ty: ClosureType::Diffuse,
            weight: 1.0,
            base_color: Vec3 {
                x: 0.8,
                y: 0.8,
                z: 0.8,
            },
            metallic: 0.0,
            roughness: 0.5,
            ior: 1.5,
            f0: Vec3 {
                x: 0.04,
                y: 0.04,
                z: 0.04,
            },
            normal: Vec3::default(),
            thickness: 0.0,
            layer_mask: 1.0,
            emissive: Vec3::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ClosureMaterial {
    pub closures: [MaterialClosure; kMaxClosureCount],
    pub closure_count: u32,
    pub coverage_mask: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct ClosureContribution {
    pub ty: ClosureType,
    pub weight: f32,
    pub raw_weight: f32,
    pub diffuse: Vec3,
    pub f0: Vec3,
    pub normal: Vec3,
    pub roughness: f32,
    pub metallic: f32,
    pub ior: f32,
    pub transmission: f32,
    pub clearcoat: f32,
    pub thickness: f32,
    pub emissive: Vec3,
}

impl Default for ClosureContribution {
    fn default() -> Self {
        Self {
            ty: ClosureType::Diffuse,
            weight: 0.0,
            raw_weight: 0.0,
            diffuse: Vec3::default(),
            f0: Vec3::default(),
            normal: Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            roughness: 1.0,
            metallic: 0.0,
            ior: 1.5,
            transmission: 0.0,
            clearcoat: 0.0,
            thickness: 0.0,
            emissive: Vec3::default(),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ClosureComposite {
    pub closure_count: u32,
    pub closures: [ClosureContribution; kMaxClosureCount],
    pub diffuse: Vec3,
    pub f0: Vec3,
    pub normal: Vec3,
    pub emissive: Vec3,
    pub roughness: f32,
    pub metallic: f32,
    pub transmission: f32,
    pub clearcoat: f32,
    pub coverage: f32,
    pub weight_sum: f32,
    pub coat_attenuation: f32,
}

impl Default for ClosureComposite {
    fn default() -> Self {
        Self {
            closure_count: 0,
            closures: [ClosureContribution::default(); kMaxClosureCount],
            diffuse: Vec3::default(),
            f0: Vec3::default(),
            normal: Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            emissive: Vec3::default(),
            roughness: 1.0,
            metallic: 0.0,
            transmission: 0.0,
            clearcoat: 0.0,
            coverage: 0.0,
            weight_sum: 0.0,
            coat_attenuation: 1.0,
        }
    }
}

fn finite_or(value: f32, fallback: f32) -> f32 {
    if value.is_finite() { value } else { fallback }
}

fn clamp01(value: f32) -> f32 {
    finite_or(value, 0.0).clamp(0.0, 1.0)
}

fn clamp01_vec(value: Vec3) -> Vec3 {
    Vec3 {
        x: clamp01(value.x),
        y: clamp01(value.y),
        z: clamp01(value.z),
    }
}

fn clamp_roughness(value: f32) -> f32 {
    finite_or(value, 0.5).clamp(0.045, 1.0)
}

fn safe_normal(candidate: Vec3, fallback: Vec3) -> Vec3 {
    let squared = candidate.x * candidate.x + candidate.y * candidate.y + candidate.z * candidate.z;
    if !squared.is_finite() || squared <= 1e-12 {
        let length =
            (fallback.x * fallback.x + fallback.y * fallback.y + fallback.z * fallback.z).sqrt();
        if length > 0.0 && length.is_finite() {
            return Vec3 {
                x: fallback.x / length,
                y: fallback.y / length,
                z: fallback.z / length,
            };
        }
        return Vec3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        };
    }
    let inverse = 1.0 / squared.sqrt();
    Vec3 {
        x: candidate.x * inverse,
        y: candidate.y * inverse,
        z: candidate.z * inverse,
    }
}

fn add_scaled(base: &mut Vec3, value: Vec3, scale: f32) {
    base.x += value.x * scale;
    base.y += value.y * scale;
    base.z += value.z * scale;
}

#[must_use]
pub fn closure_fresnel(f0: f32, cos_theta: f32) -> f32 {
    let m = (1.0 - clamp01(cos_theta)).max(0.0);
    let m2 = m * m;
    clamp01(f0 + (1.0 - f0) * (m2 * m2 * m))
}

#[must_use]
pub fn closure_ior_f0(ior: f32) -> f32 {
    let n = finite_or(ior, 1.5).clamp(1.0001, 3.0);
    let r = (n - 1.0) / (n + 1.0);
    clamp01(r * r)
}

#[must_use]
pub fn closure_effective_f0(closure: &MaterialClosure) -> Vec3 {
    match closure.ty {
        ClosureType::Diffuse => Vec3::default(),
        ClosureType::Specular => {
            let metallic = clamp01(closure.metallic);
            let base = clamp01_vec(closure.base_color);
            clamp01_vec(Vec3 {
                x: 0.04 + (base.x - 0.04) * metallic,
                y: 0.04 + (base.y - 0.04) * metallic,
                z: 0.04 + (base.z - 0.04) * metallic,
            })
        }
        ClosureType::Transmission | ClosureType::Clearcoat => {
            let f = closure_ior_f0(closure.ior);
            Vec3 { x: f, y: f, z: f }
        }
        ClosureType::Custom => clamp01_vec(closure.f0),
    }
}

#[must_use]
pub fn evaluate_closure_material(
    material: &ClosureMaterial,
    geometric_normal: Vec3,
    view: Vec3,
    coverage_mask: f32,
) -> ClosureComposite {
    let count = (material.closure_count as usize).min(kMaxClosureCount);
    let up = Vec3 {
        x: 0.0,
        y: 1.0,
        z: 0.0,
    };
    if count == 0 {
        let normal = safe_normal(geometric_normal, up);
        let mut composite = ClosureComposite {
            normal,
            ..ClosureComposite::default()
        };
        composite.closures[0].normal = composite.normal;
        return composite;
    }
    let n = safe_normal(geometric_normal, up);
    let v = safe_normal(view, n);
    let no_v = clamp01(n.x * v.x + n.y * v.y + n.z * v.z);
    let mask = clamp01(coverage_mask);

    let mut raw = [0f32; kMaxClosureCount];
    let mut raw_total = 0f32;
    for (index, slot) in raw.iter_mut().enumerate().take(count) {
        let closure = &material.closures[index];
        let mut value = clamp01(closure.weight) * clamp01(closure.layer_mask);
        if material.coverage_mask && index > 0 {
            value *= mask;
        }
        *slot = value;
        raw_total += value;
    }
    let scale = if raw_total > 1.0 {
        1.0 / raw_total
    } else {
        1.0
    };
    let weights: Vec<f32> = raw[..count].iter().map(|value| value * scale).collect();

    let mut coat_energy = 0f32;
    for (index, weight) in weights.iter().enumerate() {
        let closure = &material.closures[index];
        if closure.ty != ClosureType::Clearcoat {
            continue;
        }
        let f0 = closure_effective_f0(closure);
        coat_energy += weight
            * closure_fresnel(f0.x, no_v)
                .max(closure_fresnel(f0.y, no_v))
                .max(closure_fresnel(f0.z, no_v));
    }
    let attenuation = 1.0 - clamp01(coat_energy);

    let mut composite = ClosureComposite {
        closure_count: count as u32,
        coverage: raw_total.min(1.0),
        weight_sum: raw_total.min(1.0),
        coat_attenuation: attenuation,
        ..ClosureComposite::default()
    };
    composite.closures[0].normal = n;

    let mut roughness_sum = 0f32;
    let mut roughness_weight = 0f32;
    for index in 0..count {
        let closure = &material.closures[index];
        let out = &mut composite.closures[index];
        out.ty = closure.ty;
        out.raw_weight = raw[index];
        out.diffuse = clamp01_vec(closure.base_color);
        out.normal = safe_normal(closure.normal, n);
        out.roughness = clamp_roughness(closure.roughness);
        out.metallic = clamp01(closure.metallic);
        out.ior = finite_or(closure.ior, 1.5).clamp(1.0001, 3.0);
        out.thickness = finite_or(closure.thickness, 0.0).max(0.0);
        out.emissive = clamp01_vec(closure.emissive);
        out.f0 = closure_effective_f0(closure);
        match closure.ty {
            ClosureType::Transmission => {
                out.transmission = 1.0;
                out.weight = weights[index] * attenuation;
            }
            ClosureType::Clearcoat => {
                out.clearcoat = 1.0;
                out.weight = weights[index];
            }
            _ => {
                out.weight = weights[index] * attenuation;
            }
        }
        let weight = out.weight;
        let (diffuse, f0, emissive, normal, roughness) =
            (out.diffuse, out.f0, out.emissive, out.normal, out.roughness);
        if matches!(closure.ty, ClosureType::Diffuse | ClosureType::Transmission) {
            add_scaled(&mut composite.diffuse, diffuse, weight);
        }
        if matches!(
            closure.ty,
            ClosureType::Specular | ClosureType::Custom | ClosureType::Clearcoat
        ) {
            add_scaled(&mut composite.f0, f0, weight);
        }
        if closure.ty == ClosureType::Transmission {
            composite.transmission += weight;
        }
        if closure.ty == ClosureType::Clearcoat {
            composite.clearcoat += weight;
        }
        if weight > 0.0 {
            roughness_sum += roughness * weight;
            roughness_weight += weight;
        }
        add_scaled(&mut composite.emissive, emissive, weight);
        add_scaled(&mut composite.normal, normal, weight);
    }

    composite.normal = safe_normal(composite.normal, n);
    composite.diffuse = clamp01_vec(composite.diffuse);
    composite.f0 = clamp01_vec(composite.f0);
    composite.emissive = clamp01_vec(composite.emissive);
    composite.transmission = clamp01(composite.transmission);
    composite.clearcoat = clamp01(composite.clearcoat);
    composite.roughness = if roughness_weight > 0.0 {
        clamp_roughness(roughness_sum / roughness_weight)
    } else {
        1.0
    };
    let metallic: f32 = composite.closures[..count]
        .iter()
        .filter(|out| matches!(out.ty, ClosureType::Specular | ClosureType::Custom))
        .map(|out| out.weight)
        .sum();
    composite.metallic = clamp01(metallic);
    composite
}

#[must_use]
pub fn closure_directional_albedo(composite: &ClosureComposite, cos_theta: f32) -> f32 {
    let no_v = finite_or(cos_theta, 1e-4).clamp(1e-4, 1.0);
    let mut total = 0f32;
    for closure in composite
        .closures
        .iter()
        .take(composite.closure_count as usize)
    {
        if closure.weight <= 0.0 {
            continue;
        }
        let albedo = match closure.ty {
            ClosureType::Diffuse => {
                let d = clamp01_vec(closure.diffuse);
                d.x.max(d.y).max(d.z)
            }
            ClosureType::Transmission => 1.0,
            _ => closure_fresnel(closure.f0.x, no_v)
                .max(closure_fresnel(closure.f0.y, no_v))
                .max(closure_fresnel(closure.f0.z, no_v)),
        };
        total += closure.weight * albedo;
    }
    total
}

// ---- graph node bridge -----------------------------------------------------

#[must_use]
pub fn read_closure_node(node: &Node) -> MaterialClosure {
    let ty = match node.closure_type.min(ClosureType::Custom as u32) {
        0 => ClosureType::Diffuse,
        1 => ClosureType::Specular,
        2 => ClosureType::Transmission,
        3 => ClosureType::Clearcoat,
        _ => ClosureType::Custom,
    };
    MaterialClosure {
        ty,
        weight: node.value.w,
        base_color: Vec3 {
            x: node.value.x,
            y: node.value.y,
            z: node.value.z,
        },
        metallic: node.closure_params.x,
        roughness: node.closure_params.y,
        ior: node.closure_params.z,
        layer_mask: node.closure_params.w,
        f0: Vec3 {
            x: node.closure_f0.x,
            y: node.closure_f0.y,
            z: node.closure_f0.z,
        },
        thickness: node.closure_f0.w,
        normal: Vec3 {
            x: node.closure_normal.x,
            y: node.closure_normal.y,
            z: node.closure_normal.z,
        },
        ..MaterialClosure::default()
    }
}

pub fn write_closure_node(node: &mut Node, closure: &MaterialClosure, coverage_mask: bool) {
    node.closure_type = closure.ty as u32;
    node.closure_flags = u32::from(coverage_mask);
    node.value = crate::types::Vec4::new(
        closure.base_color.x,
        closure.base_color.y,
        closure.base_color.z,
        closure.weight,
    );
    node.closure_params = crate::types::Vec4::new(
        closure.metallic,
        closure.roughness,
        closure.ior,
        closure.layer_mask,
    );
    node.closure_f0 =
        crate::types::Vec4::new(closure.f0.x, closure.f0.y, closure.f0.z, closure.thickness);
    node.closure_normal =
        crate::types::Vec4::new(closure.normal.x, closure.normal.y, closure.normal.z, 0.0);
}

pub fn compile_closure_material(graph: &MaterialGraph) -> Result<ClosureMaterial, String> {
    let mut nodes: Vec<&Node> = graph
        .nodes()
        .iter()
        .filter(|node| node.kind == NodeKind::Closure)
        .collect();
    nodes.sort_by_key(|node| node.id);
    let mut material = ClosureMaterial::default();
    if nodes.is_empty() {
        return Ok(material);
    }
    let mut error = String::new();
    if nodes.len() > kMaxClosureCount {
        error = format!(
            "material has {} closure nodes; the limit is {}",
            nodes.len(),
            kMaxClosureCount
        );
        nodes.truncate(kMaxClosureCount);
    }
    let mut coverage = false;
    for (index, node) in nodes.iter().enumerate() {
        material.closures[index] = read_closure_node(node);
        coverage |= node.closure_flags & 1 != 0;
    }
    material.closure_count = nodes.len() as u32;
    material.coverage_mask = coverage;
    if error.is_empty() {
        Ok(material)
    } else {
        Err(error)
    }
}
