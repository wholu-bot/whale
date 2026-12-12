//! Deterministic polyphonic synth, ported from `AudioSynth.h/.cpp`:
//! subtractive voice bank (sine / BLEP saw / xorshift noise), ADSR
//! envelope, per-voice one-pole / resonant SVF / 4-pole ladder filter,
//! pitch bend, and exponential portamento in semitone space. Voice
//! stealing prefers a releasing voice, then the quietest, then the
//! oldest. Output is the voice sum through the mixer soft clip.

use crate::types::{db_to_linear, flush_denormal, kAudioChannels, kAudioSampleRate, soft_clip};

pub const K_AUDIO_SYNTH_MAX_VOICES: usize = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioSynthWaveform {
    Sine = 0,
    Saw = 1,
    Noise = 2,
}

#[derive(Clone, Copy, Debug)]
pub struct AudioSynthParams {
    pub waveform: AudioSynthWaveform,
    pub gain_db: f32,
    pub attack_seconds: f32,
    pub decay_seconds: f32,
    pub sustain: f32,
    pub release_seconds: f32,
    pub gain_smoothing_seconds: f32,
    pub max_voices: u32,
    pub filter_cutoff_hz: f32,
    pub filter_resonance: f32,
    pub filter_ladder: bool,
    pub pitch_bend_semitones: f32,
    pub portamento_seconds: f32,
}

impl Default for AudioSynthParams {
    fn default() -> Self {
        Self {
            waveform: AudioSynthWaveform::Sine,
            gain_db: -12.0,
            attack_seconds: 0.01,
            decay_seconds: 0.10,
            sustain: 0.70,
            release_seconds: 0.20,
            gain_smoothing_seconds: 0.005,
            max_voices: 8,
            filter_cutoff_hz: 0.0,
            filter_resonance: 0.0,
            filter_ladder: false,
            pitch_bend_semitones: 0.0,
            portamento_seconds: 0.0,
        }
    }
}

fn clamp_finite(value: f32, low: f32, high: f32) -> f32 {
    if !value.is_finite() {
        return if low > 0.0 { low } else { 0.0 };
    }
    value.clamp(low, high)
}

fn splitmix64(mut value: u64) -> u64 {
    value = value.wrapping_add(0x9E37_79B9_7F4A_7C15);
    value = (value ^ (value >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    value ^ (value >> 31)
}

fn poly_blep(phase: f64, increment: f64) -> f32 {
    if increment <= 0.0 || increment >= 1.0 {
        return 0.0;
    }
    if phase < increment {
        let t = phase / increment;
        (t + t - t * t - 1.0) as f32
    } else if phase > 1.0 - increment {
        let t = (phase - 1.0) / increment;
        (t * t + t + t + 1.0) as f32
    } else {
        0.0
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Stage {
    Idle,
    Attack,
    Decay,
    Sustain,
    Release,
}

#[derive(Clone)]
struct Voice {
    stage: Stage,
    note: u8,
    velocity: f32,
    bend_semitones: f32,
    level: f32,
    stage_start: f32,
    stage_pos: u32,
    attack_samples: u32,
    decay_samples: u32,
    release_samples: u32,
    serial: u64,
    rng: u64,
    phase: f64,
    increment: f64,
    glide_start: f64,
    glide_target: f64,
    glide_note: f64,
    glide_samples: u32,
    glide_pos: u32,
    filter_state: f32,
    filter_band: f32,
    ladder: [f32; 4],
}

impl Default for Voice {
    fn default() -> Self {
        Self {
            stage: Stage::Idle,
            note: 0,
            velocity: 1.0,
            bend_semitones: 0.0,
            level: 0.0,
            stage_start: 0.0,
            stage_pos: 0,
            attack_samples: 0,
            decay_samples: 0,
            release_samples: 0,
            serial: 0,
            rng: 1,
            phase: 0.0,
            increment: 0.0,
            glide_start: 0.0,
            glide_target: 0.0,
            glide_note: 0.0,
            glide_samples: 0,
            glide_pos: 0,
            filter_state: 0.0,
            filter_band: 0.0,
            ladder: [0.0; 4],
        }
    }
}

fn increment_for_note(sample_rate: u32, note: f64) -> f64 {
    let frequency = 440.0 * 2f64.powf((note - 69.0) / 12.0);
    (frequency / sample_rate as f64).clamp(1.0e-6, 0.49)
}

fn voice_increment(sample_rate: u32, bend: f32, voice: &Voice) -> f64 {
    increment_for_note(
        sample_rate,
        voice.note as f64 + bend as f64 + voice.bend_semitones as f64,
    )
}

pub struct AudioSynth {
    voices: [Voice; K_AUDIO_SYNTH_MAX_VOICES],
    params: AudioSynthParams,
    sample_rate: u32,
    stolen_voices: u32,
    serial: u64,
    last_note: u8,
    has_last_note: bool,
    smoothed_gain: f32,
    filter_coefficient: f32,
    filter_svf_f: f32,
    filter_svf_damping: f32,
    prepared: bool,
}

impl Default for AudioSynth {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioSynth {
    #[must_use]
    pub fn new() -> Self {
        Self {
            voices: std::array::from_fn(|_| Voice::default()),
            params: AudioSynthParams::default(),
            sample_rate: kAudioSampleRate,
            stolen_voices: 0,
            serial: 0,
            last_note: 0,
            has_last_note: false,
            smoothed_gain: 0.0,
            filter_coefficient: 0.0,
            filter_svf_f: 0.0,
            filter_svf_damping: 2.0,
            prepared: false,
        }
    }

    pub fn prepare(&mut self, sample_rate: u32) {
        self.sample_rate = if sample_rate < 1000 {
            kAudioSampleRate
        } else if sample_rate > 384_000 {
            384_000
        } else {
            sample_rate
        };
        self.prepared = true;
        self.reset();
        self.smoothed_gain = db_to_linear(self.params.gain_db);
        self.update_filter_coefficient();
    }

    pub fn reset(&mut self) {
        for voice in &mut self.voices {
            *voice = Voice::default();
        }
        self.stolen_voices = 0;
        self.serial = 0;
        self.last_note = 0;
        self.has_last_note = false;
        self.smoothed_gain = db_to_linear(self.params.gain_db);
    }

    fn update_filter_coefficient(&mut self) {
        const TWO_PI: f32 = std::f32::consts::TAU;
        const PI: f32 = std::f32::consts::PI;
        let maximum = self.sample_rate as f32 * 0.45;
        let cutoff = clamp_finite(self.params.filter_cutoff_hz, 0.0, maximum);
        self.params.filter_cutoff_hz = cutoff;
        self.filter_coefficient = if cutoff <= 0.0 {
            0.0
        } else {
            1.0 - (-TWO_PI * cutoff / self.sample_rate as f32).exp()
        };
        self.filter_coefficient = clamp_finite(self.filter_coefficient, 0.0, 1.0);
        self.params.filter_resonance = clamp_finite(self.params.filter_resonance, 0.0, 0.95);
        let resonance = self.params.filter_resonance;
        self.filter_svf_f = if cutoff <= 0.0 {
            0.0
        } else {
            2.0 * (PI * cutoff / self.sample_rate as f32).sin()
        };
        self.filter_svf_damping = (2.0 * (1.0 - resonance)).max(0.1);
    }

    fn increment_for_note(&self, note: f64) -> f64 {
        increment_for_note(self.sample_rate, note)
    }

    fn voice_increment(&self, voice: &Voice) -> f64 {
        voice_increment(self.sample_rate, self.params.pitch_bend_semitones, voice)
    }

    pub fn set_params(&mut self, params: AudioSynthParams) {
        self.params = params;
        self.params.gain_db = clamp_finite(self.params.gain_db, -96.0, 24.0);
        self.params.attack_seconds = clamp_finite(self.params.attack_seconds, 0.0, 10.0);
        self.params.decay_seconds = clamp_finite(self.params.decay_seconds, 0.0, 10.0);
        self.params.sustain = clamp_finite(self.params.sustain, 0.0, 1.0);
        self.params.release_seconds = clamp_finite(self.params.release_seconds, 0.0, 10.0);
        self.params.gain_smoothing_seconds =
            clamp_finite(self.params.gain_smoothing_seconds, 0.0, 1.0);
        self.params.max_voices = self
            .params
            .max_voices
            .clamp(1, K_AUDIO_SYNTH_MAX_VOICES as u32);
        self.params.pitch_bend_semitones =
            clamp_finite(self.params.pitch_bend_semitones, -24.0, 24.0);
        self.params.portamento_seconds = clamp_finite(self.params.portamento_seconds, 0.0, 10.0);
        self.update_filter_coefficient();
        let sample_rate = self.sample_rate;
        let bend = self.params.pitch_bend_semitones;
        let portamento = self.params.portamento_seconds;
        for index in 0..self.params.max_voices as usize {
            let voice = &mut self.voices[index];
            if voice.stage == Stage::Idle {
                continue;
            }
            if portamento <= 0.0 {
                voice.glide_samples = 0;
                voice.glide_pos = 0;
                voice.increment = voice_increment(sample_rate, bend, voice);
                continue;
            }
            if voice.glide_samples != 0 && voice.glide_pos < voice.glide_samples {
                voice.glide_start = voice.glide_note;
                voice.glide_target = voice.note as f64 + bend as f64 + voice.bend_semitones as f64;
                voice.increment = increment_for_note(sample_rate, voice.glide_note);
            } else {
                voice.increment = voice_increment(sample_rate, bend, voice);
            }
        }
        for slot in self.voices.iter_mut().skip(self.params.max_voices as usize) {
            *slot = Voice::default();
        }
        if !matches!(
            self.params.waveform,
            AudioSynthWaveform::Sine | AudioSynthWaveform::Saw | AudioSynthWaveform::Noise
        ) {
            self.params.waveform = AudioSynthWaveform::Sine;
        }
    }

    #[must_use]
    pub const fn params(&self) -> &AudioSynthParams {
        &self.params
    }

    pub fn set_voice_bend(&mut self, voice_index: u32, semitones: f32) -> bool {
        if voice_index >= self.params.max_voices || !semitones.is_finite() {
            return false;
        }
        let voice = &mut self.voices[voice_index as usize];
        if voice.stage == Stage::Idle {
            return false;
        }
        voice.bend_semitones = semitones.clamp(-24.0, 24.0);
        if self.params.portamento_seconds <= 0.0
            || voice.glide_samples == 0
            || voice.glide_pos >= voice.glide_samples
        {
            let increment =
                voice_increment(self.sample_rate, self.params.pitch_bend_semitones, voice);
            voice.increment = increment;
        }
        true
    }

    fn seconds_to_samples(&self, seconds: f32) -> u32 {
        if seconds.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return 0;
        }
        let samples = seconds * self.sample_rate as f32;
        if samples.partial_cmp(&1.0) != Some(std::cmp::Ordering::Greater)
            && samples.partial_cmp(&1.0) != Some(std::cmp::Ordering::Equal)
        {
            return 1;
        }
        samples as u32
    }

    fn start_attack(&mut self, index: usize) {
        let (attack, decay, sustain) = (
            self.seconds_to_samples(self.params.attack_seconds),
            self.seconds_to_samples(self.params.decay_seconds),
            self.params.sustain,
        );
        let voice = &mut self.voices[index];
        voice.stage = Stage::Attack;
        voice.stage_pos = 0;
        voice.stage_start = clamp_finite(voice.level, 0.0, 1.0);
        voice.attack_samples = attack;
        voice.decay_samples = decay;
        if voice.attack_samples == 0 {
            voice.level = 1.0;
            voice.stage = Stage::Decay;
            if voice.decay_samples == 0 {
                voice.level = sustain;
                voice.stage = Stage::Sustain;
            }
        }
    }

    fn start_release(&mut self, index: usize) {
        let release = self.seconds_to_samples(self.params.release_seconds);
        let voice = &mut self.voices[index];
        if voice.stage == Stage::Idle {
            return;
        }
        voice.stage = Stage::Release;
        voice.stage_pos = 0;
        voice.stage_start = clamp_finite(voice.level, 0.0, 1.0);
        voice.release_samples = release;
        if voice.release_samples == 0 {
            voice.level = 0.0;
            voice.stage = Stage::Idle;
        }
    }

    fn advance(&mut self, index: usize) {
        let sustain = self.params.sustain;
        let sample_rate = self.sample_rate;
        let glide_increment = {
            let voice = &self.voices[index];
            if voice.glide_samples != 0 && voice.glide_pos < voice.glide_samples {
                let t = (voice.glide_pos + 1) as f64 / voice.glide_samples as f64;
                let note = voice.glide_start + (voice.glide_target - voice.glide_start) * t;
                let frequency = 440.0 * 2f64.powf((note - 69.0) / 12.0);
                Some((frequency / sample_rate as f64).clamp(1.0e-6, 0.49))
            } else {
                None
            }
        };
        let voice = &mut self.voices[index];
        if let Some(increment) = glide_increment {
            voice.glide_pos += 1;
            let t = voice.glide_pos as f64 / voice.glide_samples as f64;
            voice.glide_note = voice.glide_start + (voice.glide_target - voice.glide_start) * t;
            voice.increment = increment;
        }
        match voice.stage {
            Stage::Idle => voice.level = 0.0,
            Stage::Attack => {
                voice.stage_pos += 1;
                let progress = if voice.attack_samples == 0 {
                    1.0
                } else {
                    (voice.stage_pos as f32 / voice.attack_samples as f32).min(1.0)
                };
                voice.level = voice.stage_start + (1.0 - voice.stage_start) * progress;
                if voice.stage_pos >= voice.attack_samples {
                    voice.level = 1.0;
                    voice.stage = Stage::Decay;
                    voice.stage_pos = 0;
                    if voice.decay_samples == 0 {
                        voice.level = sustain;
                        voice.stage = Stage::Sustain;
                    }
                }
            }
            Stage::Decay => {
                voice.stage_pos += 1;
                let progress = if voice.decay_samples == 0 {
                    1.0
                } else {
                    (voice.stage_pos as f32 / voice.decay_samples as f32).min(1.0)
                };
                voice.level = 1.0 - (1.0 - sustain) * progress;
                if voice.stage_pos >= voice.decay_samples {
                    voice.level = sustain;
                    voice.stage = Stage::Sustain;
                }
            }
            Stage::Sustain => voice.level = sustain,
            Stage::Release => {
                voice.stage_pos += 1;
                let progress = if voice.release_samples == 0 {
                    1.0
                } else {
                    (voice.stage_pos as f32 / voice.release_samples as f32).min(1.0)
                };
                voice.level = voice.stage_start * (1.0 - progress);
                if voice.stage_pos >= voice.release_samples {
                    voice.level = 0.0;
                    voice.stage = Stage::Idle;
                }
            }
        }
        voice.level = clamp_finite(voice.level, 0.0, 1.0);
    }

    fn allocate_voice(&mut self) -> usize {
        let cap = (self.params.max_voices as usize).min(K_AUDIO_SYNTH_MAX_VOICES);
        for index in 0..cap {
            if self.voices[index].stage == Stage::Idle {
                return index;
            }
        }
        self.stolen_voices += 1;
        let mut best = 0usize;
        let mut best_releasing = self.voices[0].stage == Stage::Release;
        let mut best_level = self.voices[0].level;
        let mut best_serial = self.voices[0].serial;
        for index in 1..cap {
            let voice = &self.voices[index];
            let releasing = voice.stage == Stage::Release;
            let better = if releasing != best_releasing {
                releasing
            } else if voice.level < best_level {
                true
            } else {
                voice.level == best_level && voice.serial < best_serial
            };
            if better {
                best = index;
                best_releasing = releasing;
                best_level = voice.level;
                best_serial = voice.serial;
            }
        }
        best
    }

    pub fn note_on(&mut self, note: u32, velocity: f32) -> bool {
        if note > 127 {
            return false;
        }
        if !self.prepared {
            self.prepare(self.sample_rate);
        }
        let index = self.allocate_voice();
        let previous_level = self.voices[index].level;
        let was_active = self.voices[index].stage != Stage::Idle;
        self.serial += 1;
        let serial = self.serial;
        let glide_samples = self.seconds_to_samples(self.params.portamento_seconds);
        let has_last = self.has_last_note;
        let last = self.last_note;
        let bend = self.params.pitch_bend_semitones as f64;
        let glide = self.params.portamento_seconds > 0.0 && has_last;
        let increment = if glide {
            self.increment_for_note(last as f64 + bend)
        } else {
            0.0
        };
        let voice = &mut self.voices[index];
        voice.note = note as u8;
        voice.velocity = clamp_finite(velocity, 0.0, 1.0);
        voice.serial = serial;
        voice.phase = 0.0;
        if !was_active {
            voice.filter_state = 0.0;
            voice.filter_band = 0.0;
            voice.ladder = [0.0; 4];
        }
        let target_note = note as f64 + bend;
        voice.glide_samples = 0;
        voice.glide_pos = 0;
        voice.glide_note = target_note;
        voice.glide_start = target_note;
        voice.glide_target = target_note;
        if glide {
            voice.glide_start = last as f64 + bend;
            voice.glide_target = target_note;
            voice.glide_note = voice.glide_start;
            voice.glide_samples = glide_samples;
            voice.increment = increment;
        } else {
            voice.bend_semitones = 0.0;
            // filled below after borrow ends via voice_increment recompute
            voice.increment = 0.0;
        }
        voice.stage = Stage::Idle;
        voice.level = if was_active {
            clamp_finite(previous_level, 0.0, 1.0)
        } else {
            0.0
        };
        voice.rng = splitmix64(serial.wrapping_mul(131).wrapping_add(note as u64));
        if voice.rng == 0 {
            voice.rng = 1;
        }
        self.last_note = note as u8;
        self.has_last_note = true;
        if !glide {
            let inc = self.voice_increment(&self.voices[index]);
            self.voices[index].increment = inc;
        }
        self.start_attack(index);
        true
    }

    pub fn note_off(&mut self, note: u32) -> bool {
        if note > 127 {
            return false;
        }
        let cap = (self.params.max_voices as usize).min(K_AUDIO_SYNTH_MAX_VOICES);
        let mut found = false;
        for index in 0..cap {
            let voice = &self.voices[index];
            if voice.stage != Stage::Idle
                && voice.stage != Stage::Release
                && voice.note == note as u8
            {
                found = true;
                self.start_release(index);
            }
        }
        found
    }

    pub fn all_notes_off(&mut self) {
        let cap = (self.params.max_voices as usize).min(K_AUDIO_SYNTH_MAX_VOICES);
        for index in 0..cap {
            if self.voices[index].stage != Stage::Idle && self.voices[index].stage != Stage::Release
            {
                self.start_release(index);
            }
        }
    }

    fn next_noise(voice: &mut Voice) -> f32 {
        let mut state = voice.rng;
        state ^= state >> 12;
        state ^= state << 25;
        state ^= state >> 27;
        voice.rng = state;
        #[allow(clippy::cast_precision_loss)]
        let mantissa = (state.wrapping_mul(2_685_821_657_736_338_717) >> 40) as f32;
        mantissa * (2.0 / 16_777_216.0) - 1.0
    }

    fn voice_sample(&mut self, index: usize) -> f32 {
        const TWO_PI: f64 = std::f64::consts::TAU;
        let waveform = self.params.waveform;
        let (coeff, svf_f, damping, resonance, ladder_on) = (
            self.filter_coefficient,
            self.filter_svf_f,
            self.filter_svf_damping,
            self.params.filter_resonance,
            self.params.filter_ladder,
        );
        let voice = &mut self.voices[index];
        let increment = voice.increment;
        let mut sample = match waveform {
            AudioSynthWaveform::Sine => (voice.phase * TWO_PI).sin() as f32,
            AudioSynthWaveform::Saw => {
                let naive = (voice.phase * 2.0 - 1.0) as f32;
                naive - poly_blep(voice.phase, increment)
            }
            AudioSynthWaveform::Noise => Self::next_noise(voice),
        };
        voice.phase += increment;
        if voice.phase >= 1.0 {
            voice.phase -= voice.phase.floor();
        }
        if ladder_on && coeff > 0.0 {
            let feedback = (resonance * 0.9).clamp(0.0, 0.85);
            let mut input = sample - feedback * voice.ladder[3];
            for stage in &mut voice.ladder {
                *stage += (input - *stage) * coeff;
                input = *stage;
            }
            sample = flush_denormal(voice.ladder[3]);
            voice.filter_state = sample;
        } else if svf_f > 0.0 && resonance > 0.0 {
            voice.filter_state += svf_f * voice.filter_band;
            let high = sample - voice.filter_state - damping * voice.filter_band;
            voice.filter_band += svf_f * high;
            sample = flush_denormal(voice.filter_state);
        } else if coeff > 0.0 {
            voice.filter_state += (sample - voice.filter_state) * coeff;
            sample = flush_denormal(voice.filter_state);
        } else {
            voice.filter_state = sample;
        }
        sample
    }

    /// Renders `frames` stereo frames into an even-length buffer.
    pub fn render(&mut self, interleaved: &mut [f32], frames: u32) {
        if frames == 0 || interleaved.len() < frames as usize * kAudioChannels as usize {
            return;
        }
        if !self.prepared {
            self.prepare(self.sample_rate);
        }
        let target_gain = db_to_linear(self.params.gain_db);
        let smoothing = clamp_finite(self.params.gain_smoothing_seconds, 0.0, 1.0);
        let coefficient = if smoothing <= 0.0 {
            1.0
        } else {
            1.0 - (-1.0f32 / (smoothing * self.sample_rate as f32)).exp()
        };
        let cap = (self.params.max_voices as usize).min(K_AUDIO_SYNTH_MAX_VOICES);
        for frame in 0..frames as usize {
            let mut sum = 0.0f32;
            for index in 0..cap {
                if self.voices[index].stage == Stage::Idle {
                    continue;
                }
                let (level, velocity) = (self.voices[index].level, self.voices[index].velocity);
                sum += self.voice_sample(index) * level * velocity;
                self.advance(index);
            }
            self.smoothed_gain += (target_gain - self.smoothed_gain) * coefficient;
            let mut output = soft_clip(sum * self.smoothed_gain);
            if !output.is_finite() {
                output = 0.0;
            }
            output = flush_denormal(output);
            let offset = frame * kAudioChannels as usize;
            interleaved[offset] = output;
            interleaved[offset + 1] = output;
        }
    }

    #[must_use]
    pub fn active_voices(&self) -> u32 {
        let cap = (self.params.max_voices as usize).min(K_AUDIO_SYNTH_MAX_VOICES);
        (0..cap)
            .filter(|&i| self.voices[i].stage != Stage::Idle)
            .count() as u32
    }
    #[must_use]
    pub const fn stolen_voices(&self) -> u32 {
        self.stolen_voices
    }
    #[must_use]
    pub fn note_active(&self, note: u32) -> bool {
        if note > 127 {
            return false;
        }
        let cap = (self.params.max_voices as usize).min(K_AUDIO_SYNTH_MAX_VOICES);
        (0..cap).any(|i| self.voices[i].stage != Stage::Idle && self.voices[i].note == note as u8)
    }
    #[must_use]
    pub const fn smoothed_gain(&self) -> f32 {
        self.smoothed_gain
    }
    #[must_use]
    pub const fn sample_rate(&self) -> u32 {
        self.sample_rate
    }
}
