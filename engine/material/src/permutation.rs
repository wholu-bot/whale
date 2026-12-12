//! Static-switch manifest and permutation keys. Ported from
//! `MaterialPermutation.h/.cpp`.

use std::collections::{BTreeMap, HashMap};

use crate::diagnostics::{DiagnosticCode, MaterialDiagnostic};
use crate::graph::{MaterialGraph, NodeKind, kInvalidNode, kInvalidPin};
use crate::hash::{hash_bool, hash_string, hash_u32, hash_u64, kMaterialHashOffset};

pub const kMaxStaticSwitches: usize = 64;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StaticSwitch {
    pub name: String,
    pub default_value: bool,
    pub bit: u8,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SwitchManifest {
    switches: Vec<StaticSwitch>,
}

impl SwitchManifest {
    #[must_use]
    pub fn from_graph(
        graph: &MaterialGraph,
        diagnostics: Option<&mut Vec<MaterialDiagnostic>>,
    ) -> Self {
        let mut diagnostics = diagnostics;
        let mut by_name: BTreeMap<String, StaticSwitch> = BTreeMap::new();
        for node in graph.nodes() {
            if node.kind != NodeKind::StaticSwitch {
                continue;
            }
            if node.name.is_empty() {
                if let Some(diags) = diagnostics.as_mut() {
                    diags.push(MaterialDiagnostic::error(
                        DiagnosticCode::InvalidParameterName,
                        node.id,
                        kInvalidPin,
                        "static switch has an empty name",
                    ));
                }
                continue;
            }
            match by_name.get(&node.name) {
                None => {
                    by_name.insert(
                        node.name.clone(),
                        StaticSwitch {
                            name: node.name.clone(),
                            default_value: node.boolean,
                            bit: 0,
                        },
                    );
                }
                Some(existing) if existing.default_value != node.boolean => {
                    if let Some(diags) = diagnostics.as_mut() {
                        diags.push(MaterialDiagnostic::error(
                            DiagnosticCode::StaticSwitchConflict,
                            node.id,
                            kInvalidPin,
                            format!(
                                "static switch '{}' is declared with conflicting defaults",
                                node.name
                            ),
                        ));
                    }
                }
                _ => {}
            }
        }
        if by_name.len() > kMaxStaticSwitches {
            if let Some(diags) = diagnostics.as_mut() {
                diags.push(MaterialDiagnostic::error(
                    DiagnosticCode::StaticSwitchOverflow,
                    kInvalidNode,
                    kInvalidPin,
                    format!(
                        "graph declares {} static switches; the key holds {}",
                        by_name.len(),
                        kMaxStaticSwitches
                    ),
                ));
            }
            by_name.clear();
        }
        let switches = by_name
            .into_values()
            .enumerate()
            .map(|(index, mut entry)| {
                entry.bit = index as u8;
                entry
            })
            .collect();
        Self { switches }
    }

    #[must_use]
    pub fn switches(&self) -> &[StaticSwitch] {
        &self.switches
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.switches.is_empty()
    }

    #[must_use]
    pub fn find(&self, name: &str) -> Option<&StaticSwitch> {
        self.switches.iter().find(|entry| entry.name == name)
    }

    #[must_use]
    pub fn bit_for(&self, name: &str) -> Option<u8> {
        self.find(name).map(|entry| entry.bit)
    }

    #[must_use]
    pub fn key(&self, overrides: &HashMap<String, bool>) -> u64 {
        let mut bits = 0u64;
        for entry in &self.switches {
            let value = overrides
                .get(&entry.name)
                .copied()
                .unwrap_or(entry.default_value);
            if value {
                bits |= 1u64 << entry.bit;
            }
        }
        bits
    }

    #[must_use]
    pub fn value(&self, name: &str, overrides: &HashMap<String, bool>) -> Option<bool> {
        let entry = self.find(name)?;
        Some(
            overrides
                .get(&entry.name)
                .copied()
                .unwrap_or(entry.default_value),
        )
    }

    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut hash = hash_string(kMaterialHashOffset, "whale.material.switch_manifest.v1");
        hash = hash_u64(hash, self.switches.len() as u64);
        for entry in &self.switches {
            hash = hash_string(hash, &entry.name);
            hash = hash_bool(hash, entry.default_value);
            hash = hash_u32(hash, u32::from(entry.bit));
        }
        hash
    }

    #[must_use]
    pub fn generation(&self) -> u32 {
        let value = self.hash();
        ((value ^ (value >> 32)) as u32) | 1
    }
}

// Uber-shader flag bits, mirroring renderer Material.h exactly.
pub const UBER_FLAG_ALPHA_MASK: u32 = 1 << 0;
pub const UBER_FLAG_DOUBLE_SIDED: u32 = 1 << 1;
pub const UBER_FLAG_NORMAL_MAP: u32 = 1 << 2;
pub const UBER_FLAG_EMISSIVE: u32 = 1 << 3;
pub const UBER_FLAG_OCCLUSION: u32 = 1 << 4;
pub const UBER_FLAG_NO_SHADOW: u32 = 1 << 5;
pub const UBER_FLAG_TOON: u32 = 1 << 6;
pub const UBER_FLAG_HAIR: u32 = 1 << 7;
pub const UBER_FLAG_SKIN: u32 = 1 << 8;
pub const UBER_FLAG_LAYERED_COVERAGE_MASK: u32 = 1 << 9;
pub const UBER_FLAG_EYE: u32 = 1 << 10;
pub const UBER_FLAG_UNLIT: u32 = 1 << 11;
pub const UBER_FLAG_TOON_PBR_SPECULAR: u32 = 1 << 12;
pub const UBER_FLAG_CLEARCOAT: u32 = 1 << 13;
pub const UBER_FLAG_SHEEN: u32 = 1 << 14;
pub const UBER_FLAG_ANISOTROPY: u32 = 1 << 15;
pub const UBER_FLAG_TRANSMISSION: u32 = 1 << 16;

pub const UBER_PERMUTATION_ALPHA_MASK: u32 = 1 << 0;
pub const UBER_PERMUTATION_NORMAL_MAP: u32 = 1 << 1;
pub const UBER_PERMUTATION_DOUBLE_SIDED: u32 = 1 << 2;
pub const UBER_PERMUTATION_TOON: u32 = 1 << 3;
pub const UBER_PERMUTATION_SKINNED: u32 = 1 << 4;
pub const UBER_PERMUTATION_CLEARCOAT: u32 = 1 << 5;
pub const UBER_PERMUTATION_SHEEN: u32 = 1 << 6;
pub const UBER_PERMUTATION_ANISOTROPY: u32 = 1 << 7;
pub const UBER_PERMUTATION_TRANSMISSION: u32 = 1 << 8;

#[must_use]
pub fn uber_shader_permutation(material_flags: u32) -> u32 {
    let mut key = 0;
    if material_flags & UBER_FLAG_ALPHA_MASK != 0 {
        key |= UBER_PERMUTATION_ALPHA_MASK;
    }
    if material_flags & UBER_FLAG_NORMAL_MAP != 0 {
        key |= UBER_PERMUTATION_NORMAL_MAP;
    }
    if material_flags & UBER_FLAG_DOUBLE_SIDED != 0 {
        key |= UBER_PERMUTATION_DOUBLE_SIDED;
    }
    if material_flags & (UBER_FLAG_TOON | UBER_FLAG_HAIR | UBER_FLAG_SKIN) != 0 {
        key |= UBER_PERMUTATION_TOON;
    }
    if material_flags & UBER_FLAG_CLEARCOAT != 0 {
        key |= UBER_PERMUTATION_CLEARCOAT;
    }
    if material_flags & UBER_FLAG_SHEEN != 0 {
        key |= UBER_PERMUTATION_SHEEN;
    }
    if material_flags & UBER_FLAG_ANISOTROPY != 0 {
        key |= UBER_PERMUTATION_ANISOTROPY;
    }
    if material_flags & UBER_FLAG_TRANSMISSION != 0 {
        key |= UBER_PERMUTATION_TRANSMISSION;
    }
    key
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MaterialPermutationKey {
    pub switch_bits: u64,
    pub feature_bits: u32,
    pub manifest_generation: u32,
    pub value: u64,
}

impl MaterialPermutationKey {
    #[must_use]
    pub fn valid(self) -> bool {
        self.value != 0
    }
}

#[must_use]
pub fn make_permutation_key(
    manifest: &SwitchManifest,
    overrides: &HashMap<String, bool>,
    material_feature_flags: u32,
) -> MaterialPermutationKey {
    let switch_bits = manifest.key(overrides);
    let feature_bits = uber_shader_permutation(material_feature_flags);
    let manifest_generation = manifest.generation();
    let mut hash = hash_string(kMaterialHashOffset, "whale.material.permutation.v1");
    hash = hash_u64(hash, switch_bits);
    hash = hash_u32(hash, feature_bits);
    hash = hash_u32(hash, manifest_generation);
    MaterialPermutationKey {
        switch_bits,
        feature_bits,
        manifest_generation,
        value: hash,
    }
}
