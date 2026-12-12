//! Deterministic bus graph: master + 5 authored buses + reverb/delay
//! returns, per-bus effects, faders, sends and solo logic.
//! Ported from `AudioBusGraph.h/.cpp`.

use crate::dsp::{AudioDspNode, AudioDspParams, AudioDspType};
use crate::types::{AudioBus, clamp_finite, flush_denormal};

pub const kAudioBusGraphMaster: u32 = 0;
pub const kAudioBusGraphReverbReturn: u32 = 6;
pub const kAudioBusGraphDelayReturn: u32 = 7;
pub const kAudioBusGraphCount: usize = 8;
pub const kAudioMaxBusEffects: usize = 4;
pub const kAudioGraphNoBus: u8 = 0xFF;
const MAX_GAIN: f32 = 8.0;

#[must_use]
pub fn audio_bus_graph_index(bus: AudioBus) -> u32 {
    1 + bus as u32
}

struct Bus {
    name: &'static str,
    parent: u8,
    send_bus: u8,
    gain: f32,
    send_level: f32,
    mute: bool,
    solo: bool,
    effect_count: usize,
    effects: [AudioDspNode; kAudioMaxBusEffects],
}

impl Bus {
    fn new(name: &'static str) -> Self {
        Self {
            name,
            parent: kAudioBusGraphMaster as u8,
            send_bus: kAudioGraphNoBus,
            gain: 1.0,
            send_level: 0.0,
            mute: false,
            solo: false,
            effect_count: 0,
            effects: std::array::from_fn(|_| AudioDspNode::default()),
        }
    }
}

pub struct AudioBusGraph {
    buses: Vec<Bus>,
    buffers: Vec<Vec<f32>>,
    order: [u32; kAudioBusGraphCount],
    order_position: [u8; kAudioBusGraphCount],
    order_count: usize,
    order_valid: bool,
    any_solo: bool,
    solo_path: [bool; kAudioBusGraphCount],
    last_peak: [f32; kAudioBusGraphCount],
    sample_rate: u32,
    max_block_frames: u32,
    effect_nodes_active: u32,
    send_scale: f32,
    block_depth: u32,
    unbalanced_blocks: u32,
}

impl AudioBusGraph {
    #[must_use]
    pub fn new(sample_rate: u32, max_block_frames: u32) -> Self {
        let names = [
            "Master", "Music", "SFX", "UI", "Ambient", "Voice", "Reverb", "Delay",
        ];
        let mut buses: Vec<Bus> = names.iter().map(|name| Bus::new(name)).collect();
        for bus in buses.iter_mut().skip(1).take(5) {
            bus.parent = kAudioBusGraphMaster as u8;
            bus.send_bus = kAudioBusGraphReverbReturn as u8;
            bus.send_level = 0.0;
        }
        let sample_rate = sample_rate.max(8000);
        let max_block_frames = max_block_frames.clamp(16, 8192);
        let buffers = vec![vec![0.0f32; max_block_frames as usize * 2]; kAudioBusGraphCount];
        let mut graph = Self {
            buses,
            buffers,
            order: [0; kAudioBusGraphCount],
            order_position: [kAudioGraphNoBus; kAudioBusGraphCount],
            order_count: 0,
            order_valid: false,
            any_solo: false,
            solo_path: [false; kAudioBusGraphCount],
            last_peak: [0.0; kAudioBusGraphCount],
            sample_rate,
            max_block_frames,
            effect_nodes_active: 0,
            send_scale: 1.0,
            block_depth: 0,
            unbalanced_blocks: 0,
        };
        graph.order_valid = graph.rebuild_order();
        let mut reverb = AudioDspNode::new(AudioDspType::Reverb, AudioDspParams::default());
        reverb.prepare(sample_rate);
        graph.configure_effect(kAudioBusGraphReverbReturn, 0, reverb);
        let delay_params = AudioDspParams {
            delay_ms: 250.0,
            feedback: 0.35,
            wet: 1.0,
            dry: 0.0,
            ..AudioDspParams::default()
        };
        let mut delay = AudioDspNode::new(AudioDspType::Delay, delay_params);
        delay.prepare(sample_rate);
        graph.configure_effect(kAudioBusGraphDelayReturn, 0, delay);
        graph
    }

    fn valid_bus(bus: u32) -> bool {
        (bus as usize) < kAudioBusGraphCount
    }

    fn recount_effects(&mut self) {
        self.effect_nodes_active = 0;
        for bus in &self.buses {
            for node in bus.effects.iter().take(bus.effect_count) {
                if node.prepared() && node.enabled() {
                    self.effect_nodes_active += 1;
                }
            }
        }
    }

    pub fn configure_effect(&mut self, bus: u32, slot: usize, mut node: AudioDspNode) -> bool {
        if !Self::valid_bus(bus) || slot >= kAudioMaxBusEffects {
            return false;
        }
        node.prepare(self.sample_rate);
        self.buses[bus as usize].effects[slot] = node;
        self.buses[bus as usize].effect_count = self.buses[bus as usize].effect_count.max(slot + 1);
        self.recount_effects();
        true
    }

    pub fn clear_effect(&mut self, bus: u32, slot: usize) -> bool {
        if !Self::valid_bus(bus)
            || slot >= kAudioMaxBusEffects
            || self.buses[bus as usize].effect_count == 0
        {
            return false;
        }
        self.buses[bus as usize].effects[slot] = AudioDspNode::default();
        while self.buses[bus as usize].effect_count > 0
            && !self.buses[bus as usize].effects[self.buses[bus as usize].effect_count - 1]
                .prepared()
        {
            self.buses[bus as usize].effect_count -= 1;
        }
        self.recount_effects();
        true
    }

    pub fn set_effect_enabled(&mut self, bus: u32, slot: usize, enabled: bool) -> bool {
        if !Self::valid_bus(bus) || slot >= self.buses[bus as usize].effect_count {
            return false;
        }
        self.buses[bus as usize].effects[slot].set_enabled(enabled);
        self.recount_effects();
        true
    }

    pub fn set_effect_params(&mut self, bus: u32, slot: usize, params: AudioDspParams) -> bool {
        if !Self::valid_bus(bus)
            || slot >= self.buses[bus as usize].effect_count
            || !self.buses[bus as usize].effects[slot].prepared()
        {
            return false;
        }
        self.buses[bus as usize].effects[slot].set_params(params);
        true
    }

    pub fn set_bus_gain(&mut self, bus: u32, gain: f32) -> bool {
        if !Self::valid_bus(bus) {
            return false;
        }
        self.buses[bus as usize].gain = clamp_finite(gain, 0.0, MAX_GAIN);
        true
    }

    pub fn set_bus_mute(&mut self, bus: u32, mute: bool) -> bool {
        if !Self::valid_bus(bus) {
            return false;
        }
        self.buses[bus as usize].mute = mute;
        true
    }

    pub fn set_bus_solo(&mut self, bus: u32, solo: bool) -> bool {
        if !Self::valid_bus(bus) {
            return false;
        }
        self.buses[bus as usize].solo = solo;
        true
    }

    pub fn set_bus_parent(&mut self, bus: u32, parent: u32) -> bool {
        if !Self::valid_bus(bus)
            || !Self::valid_bus(parent)
            || bus == kAudioBusGraphMaster
            || bus == parent
        {
            return false;
        }
        let previous = self.buses[bus as usize].parent;
        self.buses[bus as usize].parent = parent as u8;
        if !self.rebuild_order() {
            self.buses[bus as usize].parent = previous;
            self.order_valid = self.rebuild_order();
            return false;
        }
        true
    }

    pub fn set_bus_send(&mut self, bus: u32, target: u32, level: f32) -> bool {
        if !Self::valid_bus(bus) || bus == kAudioBusGraphMaster {
            return false;
        }
        if target != u32::from(kAudioGraphNoBus) && (!Self::valid_bus(target) || target == bus) {
            return false;
        }
        let previous_target = self.buses[bus as usize].send_bus;
        let previous_level = self.buses[bus as usize].send_level;
        self.buses[bus as usize].send_bus = if target == u32::from(kAudioGraphNoBus) {
            kAudioGraphNoBus
        } else {
            target as u8
        };
        self.buses[bus as usize].send_level = if level.is_finite() {
            level.clamp(0.0, MAX_GAIN)
        } else {
            0.0
        };
        if !self.rebuild_order() {
            self.buses[bus as usize].send_bus = previous_target;
            self.buses[bus as usize].send_level = previous_level;
            self.order_valid = self.rebuild_order();
            return false;
        }
        true
    }

    pub fn set_sample_rate(&mut self, sample_rate: u32) -> bool {
        let rate = sample_rate.max(8000);
        if rate == self.sample_rate {
            return true;
        }
        self.sample_rate = rate;
        for bus in self.buses.iter_mut() {
            for node in bus.effects.iter_mut().take(bus.effect_count) {
                if node.prepared() {
                    node.prepare(rate);
                }
            }
        }
        self.recount_effects();
        true
    }

    pub fn set_send_scale(&mut self, scale: f32) {
        self.send_scale = if scale.is_finite() {
            scale.clamp(0.0, MAX_GAIN)
        } else {
            1.0
        };
    }

    #[must_use]
    pub fn send_scale(&self) -> f32 {
        self.send_scale
    }

    #[must_use]
    pub fn bus_gain(&self, bus: u32) -> f32 {
        if Self::valid_bus(bus) {
            self.buses[bus as usize].gain
        } else {
            0.0
        }
    }

    #[must_use]
    pub fn bus_mute(&self, bus: u32) -> bool {
        Self::valid_bus(bus) && self.buses[bus as usize].mute
    }

    #[must_use]
    pub fn bus_solo(&self, bus: u32) -> bool {
        Self::valid_bus(bus) && self.buses[bus as usize].solo
    }

    #[must_use]
    pub fn bus_parent(&self, bus: u32) -> u32 {
        if Self::valid_bus(bus) {
            u32::from(self.buses[bus as usize].parent)
        } else {
            kAudioGraphNoBus as u32
        }
    }

    #[must_use]
    pub fn bus_send_target(&self, bus: u32) -> u32 {
        if Self::valid_bus(bus) {
            u32::from(self.buses[bus as usize].send_bus)
        } else {
            u32::from(kAudioGraphNoBus)
        }
    }

    #[must_use]
    pub fn bus_send_level(&self, bus: u32) -> f32 {
        if Self::valid_bus(bus) {
            self.buses[bus as usize].send_level
        } else {
            0.0
        }
    }

    #[must_use]
    pub fn bus_name(&self, bus: u32) -> &'static str {
        if Self::valid_bus(bus) {
            self.buses[bus as usize].name
        } else {
            "Invalid"
        }
    }

    #[must_use]
    pub fn solo_active(&self) -> bool {
        self.any_solo
    }

    fn rebuild_order(&mut self) -> bool {
        let mut indegree = [0u32; kAudioBusGraphCount];
        for bus in 0..kAudioBusGraphCount {
            let parent = self.buses[bus].parent;
            if bus != kAudioBusGraphMaster as usize
                && parent as usize != bus
                && (parent as usize) < kAudioBusGraphCount
            {
                indegree[parent as usize] += 1;
            }
            let send = self.buses[bus].send_bus;
            if (send as usize) < kAudioBusGraphCount && send as usize != bus {
                indegree[send as usize] += 1;
            }
        }
        let mut used = [false; kAudioBusGraphCount];
        let mut next_order = [0u32; kAudioBusGraphCount];
        let mut count = 0usize;
        while count < kAudioBusGraphCount {
            let mut choice: Option<usize> = None;
            for bus in 0..kAudioBusGraphCount {
                if !used[bus] && indegree[bus] == 0 {
                    choice = Some(bus);
                    break;
                }
            }
            let Some(choice) = choice else {
                return false;
            };
            used[choice] = true;
            next_order[count] = choice as u32;
            count += 1;
            let parent = self.buses[choice].parent;
            if choice != kAudioBusGraphMaster as usize
                && parent as usize != choice
                && (parent as usize) < kAudioBusGraphCount
                && indegree[parent as usize] > 0
            {
                indegree[parent as usize] -= 1;
            }
            let send = self.buses[choice].send_bus;
            if (send as usize) < kAudioBusGraphCount
                && send as usize != choice
                && indegree[send as usize] > 0
            {
                indegree[send as usize] -= 1;
            }
        }
        self.order = next_order;
        self.order_count = count;
        self.order_position = [kAudioGraphNoBus; kAudioBusGraphCount];
        for index in 0..count {
            self.order_position[self.order[index] as usize] = index as u8;
        }
        self.order_valid = true;
        true
    }

    fn compute_solo_state(&mut self) {
        self.solo_path = [false; kAudioBusGraphCount];
        self.any_solo = false;
        for bus in 0..kAudioBusGraphCount {
            if !self.buses[bus].solo {
                continue;
            }
            self.any_solo = true;
            let mut current = bus;
            let mut guard = 0;
            while current < kAudioBusGraphCount && guard <= kAudioBusGraphCount {
                guard += 1;
                self.solo_path[current] = true;
                if current == kAudioBusGraphMaster as usize {
                    break;
                }
                current = self.buses[current].parent as usize;
            }
        }
    }

    #[must_use]
    pub fn effective_gain(&self, bus: u32) -> f32 {
        if !Self::valid_bus(bus) || self.buses[bus as usize].mute {
            return 0.0;
        }
        if self.any_solo && !self.solo_path[bus as usize] {
            return 0.0;
        }
        self.buses[bus as usize].gain
    }

    fn apply_gain(buffer: &mut [f32], gain: f32) {
        for sample in buffer {
            *sample = flush_denormal(*sample * gain);
        }
    }

    pub fn begin_block(&mut self, frames: u32) {
        let frames = frames.min(self.max_block_frames);
        if self.block_depth == 0 {
            for buffer in self.buffers.iter_mut() {
                let count = frames as usize * 2;
                buffer[..count].fill(0.0);
            }
            self.last_peak = [0.0; kAudioBusGraphCount];
        }
        self.block_depth += 1;
    }

    #[must_use]
    pub fn input_mut(&mut self, bus: u32) -> Option<&mut [f32]> {
        if Self::valid_bus(bus) {
            Some(&mut self.buffers[bus as usize])
        } else {
            None
        }
    }

    #[must_use]
    pub fn input(&self, bus: u32) -> Option<&[f32]> {
        if Self::valid_bus(bus) {
            Some(&self.buffers[bus as usize])
        } else {
            None
        }
    }

    #[must_use]
    pub fn output(&self) -> &[f32] {
        &self.buffers[kAudioBusGraphMaster as usize]
    }

    #[must_use]
    pub fn open_block_depth(&self) -> u32 {
        self.block_depth
    }

    #[must_use]
    pub fn unbalanced_blocks(&self) -> u32 {
        self.unbalanced_blocks
    }

    #[must_use]
    pub fn last_peak(&self, bus: u32) -> f32 {
        if Self::valid_bus(bus) {
            self.last_peak[bus as usize]
        } else {
            0.0
        }
    }

    #[must_use]
    pub fn effect_nodes_active(&self) -> u32 {
        self.effect_nodes_active
    }

    #[must_use]
    pub fn order_valid(&self) -> bool {
        self.order_valid
    }

    #[must_use]
    pub fn order_length(&self) -> u32 {
        self.order_count as u32
    }

    #[must_use]
    pub fn order_index(&self, bus: u32) -> u32 {
        if Self::valid_bus(bus) {
            u32::from(self.order_position[bus as usize])
        } else {
            u32::from(kAudioGraphNoBus)
        }
    }

    pub fn process(&mut self, frames_in: u32) {
        let frames = frames_in.min(self.max_block_frames);
        if frames == 0 {
            return;
        }
        let balanced_close = self.block_depth > 0;
        if balanced_close {
            self.block_depth -= 1;
        } else {
            self.unbalanced_blocks += 1;
        }
        if balanced_close && self.block_depth == 0 {
            self.last_peak = [0.0; kAudioBusGraphCount];
        }
        self.compute_solo_state();
        let mut active_effects = 0u32;
        if !self.order_valid {
            let gain = self.effective_gain(kAudioBusGraphMaster);
            let count = frames as usize * 2;
            let buffer = &mut self.buffers[kAudioBusGraphMaster as usize][..count];
            Self::apply_gain(buffer, gain);
            return;
        }
        let order = self.order;
        let count = frames as usize * 2;
        for &bus in order[..self.order_count].iter() {
            let bus = bus as usize;
            for slot in 0..self.buses[bus].effect_count {
                let node = &mut self.buses[bus].effects[slot];
                if node.prepared() && node.enabled() {
                    let buffer = &mut self.buffers[bus][..count];
                    node.process(buffer);
                    active_effects += 1;
                }
            }
            let gain = self.effective_gain(bus as u32);
            Self::apply_gain(&mut self.buffers[bus][..count], gain);
            let peak = self.buffers[bus][..count]
                .iter()
                .map(|sample| sample.abs())
                .fold(0.0f32, f32::max);
            self.last_peak[bus] = peak;
            if bus == kAudioBusGraphMaster as usize {
                continue;
            }
            let parent = self.buses[bus].parent as usize;
            if parent < kAudioBusGraphCount && parent != bus {
                for index in 0..count {
                    let value = self.buffers[bus][index];
                    self.buffers[parent][index] =
                        flush_denormal(self.buffers[parent][index] + value);
                }
            }
            let send = self.buses[bus].send_bus as usize;
            let send_level = self.buses[bus].send_level * self.send_scale;
            if send < kAudioBusGraphCount && send != bus && send_level > 0.0 {
                for index in 0..count {
                    let value = self.buffers[bus][index] * send_level;
                    self.buffers[send][index] = flush_denormal(self.buffers[send][index] + value);
                }
            }
        }
        self.effect_nodes_active = active_effects;
    }

    pub fn reset(&mut self) {
        for bus in self.buses.iter_mut() {
            for node in bus.effects.iter_mut().take(bus.effect_count) {
                node.reset();
            }
        }
        for buffer in self.buffers.iter_mut() {
            buffer.fill(0.0);
        }
        self.last_peak = [0.0; kAudioBusGraphCount];
        self.block_depth = 0;
        self.unbalanced_blocks = 0;
        self.recount_effects();
    }
}
