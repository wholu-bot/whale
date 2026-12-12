//! Impulse-response convolution engine. Ported from
//! `AudioConvolution.h/.cpp`: short responses use a direct FIR (zero
//! latency), longer ones use uniform partitioned overlap-save with an FFT
//! size of twice the block, reporting one block of latency. No allocation
//! or locking happens in `process()` after prepare/set_impulse_response.

use std::collections::VecDeque;

pub const kAudioConvolutionBlockFrames: u32 = 256;
pub const kAudioConvolutionDirectMaxFrames: u32 = kAudioConvolutionBlockFrames;
pub const kAudioConvolutionMaxIrFrames: u32 = 48000;
pub const kAudioConvolutionMaxChannels: u32 = 2;

const BLOCK: usize = kAudioConvolutionBlockFrames as usize;
const FFT_SIZE: usize = BLOCK * 2;
const BIN_COUNT: usize = BLOCK + 1;

pub struct AudioConvolution {
    sample_rate: u32,
    max_ir_frames: u32,
    ir: Vec<f32>,
    ir_frames: u32,
    ir_channels: u32,
    partitions: u32,
    latency_frames: u32,
    prepared: bool,
    ready: bool,
    direct: bool,
    // Partitioned spectra: [channel][partition][bin]
    h_re: Vec<f32>,
    h_im: Vec<f32>,
    // Frequency-domain delay line ring: [channel][slot][bin], newest first slot = fdl_pos
    fdl_re: Vec<Vec<Vec<f32>>>,
    fdl_im: Vec<Vec<Vec<f32>>>,
    fdl_pos: [usize; 2],
    previous_block: [Vec<f32>; 2],
    pending: [Vec<f32>; 2],
    pending_count: [usize; 2],
    output_queue: [VecDeque<f32>; 2],
    // Direct FIR history per channel, circular.
    direct_history: [Vec<f32>; 2],
    direct_pos: [usize; 2],
    bit_reverse: Vec<usize>,
    fft_re: Vec<f32>,
    fft_im: Vec<f32>,
    acc_re: Vec<f32>,
    acc_im: Vec<f32>,
}

impl Default for AudioConvolution {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioConvolution {
    #[must_use]
    pub fn new() -> Self {
        Self {
            sample_rate: 48000,
            max_ir_frames: kAudioConvolutionMaxIrFrames,
            ir: Vec::new(),
            ir_frames: 0,
            ir_channels: 0,
            partitions: 0,
            latency_frames: kAudioConvolutionBlockFrames,
            prepared: false,
            ready: false,
            direct: false,
            h_re: Vec::new(),
            h_im: Vec::new(),
            fdl_re: vec![Vec::new(); 2],
            fdl_im: vec![Vec::new(); 2],
            fdl_pos: [0; 2],
            previous_block: [vec![0.0; BLOCK], vec![0.0; BLOCK]],
            pending: [vec![0.0; BLOCK], vec![0.0; BLOCK]],
            pending_count: [0; 2],
            output_queue: [VecDeque::new(), VecDeque::new()],
            direct_history: [Vec::new(), Vec::new()],
            direct_pos: [0; 2],
            bit_reverse: Vec::new(),
            fft_re: vec![0.0; FFT_SIZE],
            fft_im: vec![0.0; FFT_SIZE],
            acc_re: vec![0.0; BIN_COUNT],
            acc_im: vec![0.0; BIN_COUNT],
        }
    }

    pub fn prepare(&mut self, sample_rate: u32, max_ir_frames: u32) -> bool {
        self.sample_rate = if sample_rate == 0 { 48000 } else { sample_rate };
        self.max_ir_frames = max_ir_frames;
        self.prepared = true;
        self.build_tables();
        self.reset();
        if self.ir_frames > 0 && !self.ir.is_empty() {
            self.rebuild_impulse();
        }
        true
    }

    fn build_tables(&mut self) {
        let bits = 9usize; // log2(512)
        self.bit_reverse = (0..FFT_SIZE)
            .map(|index| {
                let mut reversed = 0usize;
                let mut value = index;
                for _ in 0..bits {
                    reversed = (reversed << 1) | (value & 1);
                    value >>= 1;
                }
                reversed
            })
            .collect();
    }

    fn fft(&self, re: &mut [f32], im: &mut [f32], inverse: bool) {
        let n = re.len();
        for index in 0..n {
            let target = self.bit_reverse[index];
            if target > index {
                re.swap(index, target);
                im.swap(index, target);
            }
        }
        let mut len = 2usize;
        while len <= n {
            let angle = 2.0 * std::f32::consts::PI / len as f32 * if inverse { 1.0 } else { -1.0 };
            let wlen_re = angle.cos();
            let wlen_im = angle.sin();
            let mut start = 0usize;
            while start < n {
                let (mut w_re, mut w_im) = (1.0f32, 0.0f32);
                for offset in 0..len / 2 {
                    let u = start + offset;
                    let v = start + offset + len / 2;
                    let (u_re, u_im) = (re[u], im[u]);
                    let (v_re, v_im) = (re[v], im[v]);
                    let (v_re2, v_im2) = (v_re * w_re - v_im * w_im, v_re * w_im + v_im * w_re);
                    re[u] = u_re + v_re2;
                    im[u] = u_im + v_im2;
                    re[v] = u_re - v_re2;
                    im[v] = u_im - v_im2;
                    let (next_re, next_im) = (
                        w_re * wlen_re - w_im * wlen_im,
                        w_re * wlen_im + w_im * wlen_re,
                    );
                    w_re = next_re;
                    w_im = next_im;
                }
                start += len;
            }
            len *= 2;
        }
        if inverse {
            let scale = 1.0 / n as f32;
            for value in re.iter_mut() {
                *value *= scale;
            }
            for value in im.iter_mut() {
                *value *= scale;
            }
        }
    }

    pub fn set_impulse_response(
        &mut self,
        interleaved: &[f32],
        frames: u32,
        channels: u32,
    ) -> bool {
        if frames == 0
            || frames > kAudioConvolutionMaxIrFrames.min(self.max_ir_frames.max(1))
            || channels == 0
            || channels > kAudioConvolutionMaxChannels
            || interleaved.len() < frames as usize * channels as usize
        {
            self.clear_impulse_response();
            return false;
        }
        self.ir = interleaved[..frames as usize * channels as usize].to_vec();
        self.ir_frames = frames;
        self.ir_channels = channels;
        if self.prepared {
            self.build_tables_if_needed();
            self.rebuild_impulse();
        }
        true
    }

    fn build_tables_if_needed(&mut self) {
        if self.bit_reverse.len() != FFT_SIZE {
            self.build_tables();
        }
    }

    pub fn clear_impulse_response(&mut self) {
        self.ir.clear();
        self.ir_frames = 0;
        self.ir_channels = 0;
        self.partitions = 0;
        self.ready = false;
        self.direct = false;
        self.latency_frames = kAudioConvolutionBlockFrames;
        self.h_re.clear();
        self.h_im.clear();
        self.fdl_re = vec![Vec::new(); 2];
        self.fdl_im = vec![Vec::new(); 2];
        self.direct_history = [Vec::new(), Vec::new()];
        self.output_queue = [VecDeque::new(), VecDeque::new()];
        self.reset_histories();
    }

    fn reset_histories(&mut self) {
        for channel in 0..2 {
            self.previous_block[channel].fill(0.0);
            self.pending[channel].fill(0.0);
            self.pending_count[channel] = 0;
            self.output_queue[channel].clear();
            self.direct_pos[channel] = 0;
            for slot in self.direct_history[channel].iter_mut() {
                *slot = 0.0;
            }
            for partition in self.fdl_re[channel].iter_mut() {
                partition.fill(0.0);
            }
            for partition in self.fdl_im[channel].iter_mut() {
                partition.fill(0.0);
            }
            self.fdl_pos[channel] = 0;
        }
    }

    pub fn reset(&mut self) {
        self.reset_histories();
    }

    fn rebuild_impulse(&mut self) {
        self.reset_histories();
        self.direct = self.ir_frames <= kAudioConvolutionDirectMaxFrames;
        self.ready = self.ir_frames > 0 && !self.ir.is_empty();
        if !self.ready {
            return;
        }
        if self.direct {
            self.partitions = 0;
            self.latency_frames = 0;
            let frames = self.ir_frames as usize;
            self.direct_history = [vec![0.0; frames], vec![0.0; frames]];
            self.direct_pos = [0; 2];
            return;
        }
        self.latency_frames = kAudioConvolutionBlockFrames;
        self.partitions = self.ir_frames.div_ceil(kAudioConvolutionBlockFrames);
        let partitions = self.partitions as usize;
        self.h_re = vec![0.0; 2 * partitions * BIN_COUNT];
        self.h_im = vec![0.0; 2 * partitions * BIN_COUNT];
        self.fdl_re = vec![vec![vec![0.0; BIN_COUNT]; partitions]; 2];
        self.fdl_im = vec![vec![vec![0.0; BIN_COUNT]; partitions]; 2];
        self.fdl_pos = [0; 2];
        for channel in 0..2 {
            let ir_channel = if self.ir_channels == 1 { 0 } else { channel };
            for partition in 0..partitions {
                let mut re = vec![0.0f32; FFT_SIZE];
                let mut im = vec![0.0f32; FFT_SIZE];
                for (tap, slot) in re.iter_mut().take(BLOCK).enumerate() {
                    let frame = partition * BLOCK + tap;
                    if frame >= self.ir_frames as usize {
                        break;
                    }
                    *slot = self.ir[frame * self.ir_channels as usize + ir_channel];
                }
                self.fft(&mut re, &mut im, false);
                let base = (channel * partitions + partition) * BIN_COUNT;
                self.h_re[base..base + BIN_COUNT].copy_from_slice(&re[..BIN_COUNT]);
                self.h_im[base..base + BIN_COUNT].copy_from_slice(&im[..BIN_COUNT]);
            }
            self.output_queue[channel] = VecDeque::with_capacity(partitions * BLOCK + BLOCK);
        }
    }

    fn process_direct(&mut self, input: &[f32], output: &mut [f32], channel: usize) {
        let frames = self.ir_frames as usize;
        let ir_channel = if self.ir_channels == 1 { 0 } else { channel };
        let mut pos = self.direct_pos[channel];
        for (frame, sample) in input.iter().enumerate() {
            self.direct_history[channel][pos] = *sample;
            let mut sum = 0.0f32;
            for tap in 0..frames {
                let history_index = (pos + frames - tap) % frames;
                sum += self.ir[tap * self.ir_channels as usize + ir_channel]
                    * self.direct_history[channel][history_index];
            }
            output[frame] = sum;
            pos = (pos + 1) % frames;
        }
        self.direct_pos[channel] = pos;
    }

    fn process_block(&mut self, channel: usize) {
        let partitions = self.partitions as usize;
        // Input spectrum of [previous block | current block], in the
        // preallocated scratch buffers (no allocation on this path).
        let mut re = std::mem::take(&mut self.fft_re);
        let mut im = std::mem::take(&mut self.fft_im);
        re.clear();
        re.resize(FFT_SIZE, 0.0);
        im.clear();
        im.resize(FFT_SIZE, 0.0);
        re[..BLOCK].copy_from_slice(&self.previous_block[channel]);
        re[BLOCK..].copy_from_slice(&self.pending[channel]);
        self.fft(&mut re, &mut im, false);
        // Push into the FDL ring (newest at fdl_pos).
        self.fdl_pos[channel] = (self.fdl_pos[channel] + partitions - 1) % partitions.max(1);
        let newest = self.fdl_pos[channel];
        self.fdl_re[channel][newest][..BIN_COUNT].copy_from_slice(&re[..BIN_COUNT]);
        self.fdl_im[channel][newest][..BIN_COUNT].copy_from_slice(&im[..BIN_COUNT]);
        // Accumulate X_k * H_k.
        self.acc_re.fill(0.0);
        self.acc_im.fill(0.0);
        for partition in 0..partitions {
            let fdl_index = (newest + partition) % partitions;
            let base = (channel * partitions + partition) * BIN_COUNT;
            for bin in 0..BIN_COUNT {
                let (xr, xi) = (
                    self.fdl_re[channel][fdl_index][bin],
                    self.fdl_im[channel][fdl_index][bin],
                );
                let (hr, hi) = (self.h_re[base + bin], self.h_im[base + bin]);
                self.acc_re[bin] += xr * hr - xi * hi;
                self.acc_im[bin] += xr * hi + xi * hr;
            }
        }
        // Hermitian completion + inverse FFT, keep the last BLOCK samples.
        // Reuse the input-spectrum buffers for the inverse transform.
        let mut full_re = re;
        let mut full_im = im;
        full_re.fill(0.0);
        full_im.fill(0.0);
        full_re[..BIN_COUNT].copy_from_slice(&self.acc_re);
        full_im[..BIN_COUNT].copy_from_slice(&self.acc_im);
        for bin in 1..BLOCK {
            full_re[FFT_SIZE - bin] = self.acc_re[bin];
            full_im[FFT_SIZE - bin] = -self.acc_im[bin];
        }
        self.fft(&mut full_re, &mut full_im, true);
        for sample in &full_re[BLOCK..] {
            self.output_queue[channel].push_back(*sample);
        }
        self.fft_re = full_re;
        self.fft_im = full_im;
        self.previous_block[channel].copy_from_slice(&self.pending[channel]);
        self.pending[channel].fill(0.0);
        self.pending_count[channel] = 0;
    }

    pub fn process(&mut self, input: &[f32], output: &mut [f32], channel: u32) {
        let channel = (channel % 2) as usize;
        let count = input.len().min(output.len());
        if !self.ready {
            output[..count].fill(0.0);
            return;
        }
        if self.direct {
            self.process_direct(&input[..count], &mut output[..count], channel);
            return;
        }
        for frame in 0..count {
            output[frame] = self.output_queue[channel].pop_front().unwrap_or(0.0);
            self.pending[channel][self.pending_count[channel]] = input[frame];
            self.pending_count[channel] += 1;
            if self.pending_count[channel] == BLOCK {
                self.process_block(channel);
            }
        }
    }

    #[must_use]
    pub fn ready(&self) -> bool {
        self.ready
    }

    #[must_use]
    pub fn prepared(&self) -> bool {
        self.prepared
    }

    #[must_use]
    pub fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    #[must_use]
    pub fn impulse_frames(&self) -> u32 {
        self.ir_frames
    }

    #[must_use]
    pub fn impulse_channels(&self) -> u32 {
        self.ir_channels
    }

    #[must_use]
    pub fn partition_count(&self) -> u32 {
        self.partitions
    }

    #[must_use]
    pub fn direct_mode(&self) -> bool {
        self.direct
    }

    #[must_use]
    pub fn latency_frames(&self) -> u32 {
        self.latency_frames
    }

    #[must_use]
    pub fn allocated_bytes(&self) -> usize {
        self.ir.len() * 4
            + self.h_re.len() * 4
            + self.h_im.len() * 4
            + self
                .fdl_re
                .iter()
                .map(|c| c.iter().map(|v| v.len() * 4).sum::<usize>())
                .sum::<usize>()
            + self
                .fdl_im
                .iter()
                .map(|c| c.iter().map(|v| v.len() * 4).sum::<usize>())
                .sum::<usize>()
            + self
                .direct_history
                .iter()
                .map(|v| v.len() * 4)
                .sum::<usize>()
    }
}
