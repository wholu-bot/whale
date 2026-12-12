//! Sound class registry, ported from `SoundClass.h/.cpp`: volume/pitch
//! multiply root→leaf, music/UI flags OR-propagate, bus from nearest
//! overriding ancestor, low-pass/attenuation authored on the class itself.

use crate::types::{AudioBus, db_to_linear, linear_to_db};

pub const K_INVALID_SOUND_CLASS: u32 = 0xFFFF_FFFF;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoundClassProperties {
    pub volume_db: f32,
    pub pitch: f32,
    pub low_pass_hz: f32,
    pub attenuation_distance_scale: f32,
    pub bus: AudioBus,
    pub bus_override: bool,
    pub is_music: bool,
    pub is_ui: bool,
}
impl Default for SoundClassProperties {
    fn default() -> Self {
        Self {
            volume_db: 0.0,
            pitch: 1.0,
            low_pass_hz: 20000.0,
            attenuation_distance_scale: 1.0,
            bus: AudioBus::Sfx,
            bus_override: false,
            is_music: false,
            is_ui: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ResolvedSoundClass {
    pub volume_db: f32,
    pub volume_linear: f32,
    pub pitch: f32,
    pub low_pass_hz: f32,
    pub attenuation_distance_scale: f32,
    pub bus: AudioBus,
    pub bus_overridden: bool,
    pub is_music: bool,
    pub is_ui: bool,
}
impl Default for ResolvedSoundClass {
    fn default() -> Self {
        Self {
            volume_db: 0.0,
            volume_linear: 1.0,
            pitch: 1.0,
            low_pass_hz: 20000.0,
            attenuation_distance_scale: 1.0,
            bus: AudioBus::Sfx,
            bus_overridden: false,
            is_music: false,
            is_ui: false,
        }
    }
}

#[derive(Clone, Debug)]
struct Node {
    name: String,
    parent: u32,
    properties: SoundClassProperties,
}

#[derive(Clone, Debug, Default)]
pub struct SoundClassRegistry {
    nodes: Vec<Node>,
}
fn clamp_finite(value: f32, low: f32, high: f32, fallback: f32) -> f32 {
    if !value.is_finite() {
        fallback
    } else {
        value.clamp(low, high)
    }
}
impl SoundClassRegistry {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn add(&mut self, name: &str, parent: u32) -> u32 {
        if name.is_empty() {
            return K_INVALID_SOUND_CLASS;
        }
        if parent != K_INVALID_SOUND_CLASS && (parent as usize) >= self.nodes.len() {
            return K_INVALID_SOUND_CLASS;
        }
        if self.find(name) != K_INVALID_SOUND_CLASS {
            return K_INVALID_SOUND_CLASS;
        }
        self.nodes.push(Node {
            name: name.to_string(),
            parent,
            properties: SoundClassProperties::default(),
        });
        (self.nodes.len() - 1) as u32
    }
    pub fn find(&self, name: &str) -> u32 {
        self.nodes
            .iter()
            .position(|n| n.name == name)
            .map(|i| i as u32)
            .unwrap_or(K_INVALID_SOUND_CLASS)
    }
    pub fn set_parent(&mut self, index: u32, parent: u32) -> bool {
        if (index as usize) >= self.nodes.len() {
            return false;
        }
        if parent != K_INVALID_SOUND_CLASS {
            if (parent as usize) >= self.nodes.len() || parent == index {
                return false;
            }
            let mut cursor = parent;
            for _ in 0..self.nodes.len() {
                if cursor == index {
                    return false;
                }
                if cursor == K_INVALID_SOUND_CLASS || (cursor as usize) >= self.nodes.len() {
                    break;
                }
                cursor = self.nodes[cursor as usize].parent;
            }
            if cursor == index {
                return false;
            }
        }
        self.nodes[index as usize].parent = parent;
        true
    }
    pub fn set_properties(&mut self, index: u32, properties: SoundClassProperties) -> bool {
        if (index as usize) >= self.nodes.len() {
            return false;
        }
        let mut sanitized = properties;
        sanitized.volume_db = clamp_finite(sanitized.volume_db, -96.0, 24.0, 0.0);
        sanitized.pitch = clamp_finite(sanitized.pitch, 0.01, 8.0, 1.0);
        sanitized.low_pass_hz = clamp_finite(sanitized.low_pass_hz, 20.0, 20000.0, 20000.0);
        sanitized.attenuation_distance_scale =
            clamp_finite(sanitized.attenuation_distance_scale, 0.0, 100.0, 1.0);
        if sanitized.bus as u8 >= 5 {
            sanitized.bus = AudioBus::Sfx;
        }
        self.nodes[index as usize].properties = sanitized;
        true
    }
    pub fn properties(&self, index: u32) -> Option<&SoundClassProperties> {
        self.nodes.get(index as usize).map(|n| &n.properties)
    }
    pub fn name(&self, index: u32) -> &str {
        self.nodes
            .get(index as usize)
            .map(|n| n.name.as_str())
            .unwrap_or("")
    }
    pub fn parent(&self, index: u32) -> u32 {
        self.nodes
            .get(index as usize)
            .map(|n| n.parent)
            .unwrap_or(K_INVALID_SOUND_CLASS)
    }
    pub fn resolve(&self, index: u32) -> ResolvedSoundClass {
        let mut resolved = ResolvedSoundClass::default();
        if (index as usize) >= self.nodes.len() {
            return resolved;
        }
        let mut chain: Vec<u32> = Vec::new();
        let mut cursor = index;
        while cursor != K_INVALID_SOUND_CLASS
            && (cursor as usize) < self.nodes.len()
            && chain.len() < 64
        {
            chain.push(cursor);
            cursor = self.nodes[cursor as usize].parent;
        }
        let mut volume_linear = 1.0f32;
        for &node_idx in chain.iter().rev() {
            let properties = &self.nodes[node_idx as usize].properties;
            volume_linear *= db_to_linear(properties.volume_db);
            resolved.pitch *= properties.pitch.clamp(0.01, 8.0);
            resolved.is_music = resolved.is_music || properties.is_music;
            resolved.is_ui = resolved.is_ui || properties.is_ui;
            if properties.bus_override {
                resolved.bus = properties.bus;
                resolved.bus_overridden = true;
            }
            resolved.low_pass_hz = properties.low_pass_hz.clamp(20.0, 20000.0);
            resolved.attenuation_distance_scale =
                properties.attenuation_distance_scale.clamp(0.0, 100.0);
        }
        resolved.volume_linear = volume_linear;
        resolved.volume_db = linear_to_db(volume_linear);
        resolved.pitch = resolved.pitch.clamp(0.01, 8.0);
        resolved
    }
    pub fn resolve_by_name(&self, name: &str) -> ResolvedSoundClass {
        self.resolve(self.find(name))
    }
    pub fn len(&self) -> usize {
        self.nodes.len()
    }
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }
    pub fn clear(&mut self) {
        self.nodes.clear();
    }
}
