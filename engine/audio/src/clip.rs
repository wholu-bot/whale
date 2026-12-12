//! Decoded clips and the clip store. Ported from `AudioClip.h/.cpp`.
//! The C++ loader goes through miniaudio; this port parses WAV
//! (PCM 8/16/24/32-bit and IEEE float) directly, which covers the cooked
//! asset formats the engine itself writes.

use std::path::Path;

use crate::types::{kAudioMaxResidentClipBytes, kAudioResidentBudgetBytes, kAudioSampleRate};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioStorage {
    Resident = 0,
    Stream = 1,
    Auto = 2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AudioError {
    None = 0,
    FileNotFound,
    UnsupportedFormat,
    TooManyChannels,
    Empty,
    DecodeFailed,
    BudgetExceeded,
    NoStreamSlot,
}

impl AudioError {
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::FileNotFound => "file_not_found",
            Self::UnsupportedFormat => "unsupported_format",
            Self::TooManyChannels => "too_many_channels",
            Self::Empty => "empty",
            Self::DecodeFailed => "decode_failed",
            Self::BudgetExceeded => "budget_exceeded",
            Self::NoStreamSlot => "no_stream_slot",
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AudioClipInfo {
    pub channels: u32,
    pub sample_rate: u32,
    pub frames: u64,
}

pub struct AudioClip {
    channels: u32,
    sample_rate: u32,
    frames: u64,
    storage: AudioStorage,
    path: String,
    pcm: Vec<f32>,
    loop_begin_frame: u32,
    loop_end_frame: u32,
}

const MAX_CHANNELS: u32 = 2;

struct WavData {
    channels: u32,
    sample_rate: u32,
    frames: u64,
    pcm: Vec<f32>,
}

fn parse_wav(bytes: &[u8]) -> Result<WavData, AudioError> {
    if bytes.len() < 44 || &bytes[0..4] != b"RIFF" || &bytes[8..12] != b"WAVE" {
        return Err(AudioError::UnsupportedFormat);
    }
    let mut format: Option<(u16, u16, u32, u16)> = None; // (audio_format, channels, rate, bits)
    let mut data: Option<&[u8]> = None;
    let mut pos = 12usize;
    while pos + 8 <= bytes.len() {
        let id = &bytes[pos..pos + 4];
        let size = u32::from_le_bytes(bytes[pos + 4..pos + 8].try_into().unwrap()) as usize;
        let body_start = pos + 8;
        let body_end = (body_start + size).min(bytes.len());
        match id {
            b"fmt " => {
                if size >= 16 {
                    let audio_format =
                        u16::from_le_bytes(bytes[body_start..body_start + 2].try_into().unwrap());
                    let channels = u16::from_le_bytes(
                        bytes[body_start + 2..body_start + 4].try_into().unwrap(),
                    );
                    let rate = u32::from_le_bytes(
                        bytes[body_start + 4..body_start + 8].try_into().unwrap(),
                    );
                    let bits = u16::from_le_bytes(
                        bytes[body_start + 14..body_start + 16].try_into().unwrap(),
                    );
                    format = Some((audio_format, channels, rate, bits));
                }
            }
            b"data" => data = Some(&bytes[body_start..body_end]),
            _ => {}
        }
        pos = body_start + size + (size & 1);
    }
    let (audio_format, channels, sample_rate, bits) = format.ok_or(AudioError::DecodeFailed)?;
    if channels == 0 {
        return Err(AudioError::DecodeFailed);
    }
    if channels as u32 > MAX_CHANNELS {
        return Err(AudioError::TooManyChannels);
    }
    let data = data.ok_or(AudioError::DecodeFailed)?;
    let bytes_per_sample = (bits / 8) as usize;
    if bytes_per_sample == 0 {
        return Err(AudioError::UnsupportedFormat);
    }
    let frame_bytes = bytes_per_sample * channels as usize;
    let frames = (data.len() / frame_bytes) as u64;
    if frames == 0 {
        return Err(AudioError::Empty);
    }
    let mut pcm = Vec::with_capacity(frames as usize * channels as usize);
    let sample_count = frames as usize * channels as usize;
    for index in 0..sample_count {
        let start = index * bytes_per_sample;
        let chunk = &data[start..start + bytes_per_sample];
        let value = match (audio_format, bits) {
            (1, 8) => (chunk[0] as f32 - 128.0) / 128.0,
            (1, 16) => f32::from(i16::from_le_bytes(chunk.try_into().unwrap())) / 32768.0,
            (1, 24) => {
                let v =
                    i32::from(chunk[0]) | (i32::from(chunk[1]) << 8) | (i32::from(chunk[2]) << 16);
                let signed = if v & 0x80_0000 != 0 {
                    v - 0x1_000_000
                } else {
                    v
                };
                signed as f32 / 8388608.0
            }
            (1, 32) => i32::from_le_bytes(chunk.try_into().unwrap()) as f32 / 2147483648.0,
            (3, 32) => f32::from_le_bytes(chunk.try_into().unwrap()),
            _ => return Err(AudioError::UnsupportedFormat),
        };
        pcm.push(value);
    }
    Ok(WavData {
        channels: channels as u32,
        sample_rate,
        frames,
        pcm,
    })
}

fn read_file(path: &str) -> Result<Vec<u8>, AudioError> {
    std::fs::read(Path::new(path)).map_err(|_| AudioError::FileNotFound)
}

impl AudioClip {
    #[must_use]
    pub fn empty() -> Self {
        Self {
            channels: 0,
            sample_rate: kAudioSampleRate,
            frames: 0,
            storage: AudioStorage::Resident,
            path: String::new(),
            pcm: Vec::new(),
            loop_begin_frame: 0,
            loop_end_frame: 0,
        }
    }

    pub fn load_resident(path: &str) -> Result<Self, AudioError> {
        let bytes = read_file(path)?;
        let wav = parse_wav(&bytes)?;
        Ok(Self {
            channels: wav.channels,
            sample_rate: wav.sample_rate,
            frames: wav.frames,
            storage: AudioStorage::Resident,
            path: path.to_string(),
            pcm: wav.pcm,
            loop_begin_frame: 0,
            loop_end_frame: 0,
        })
    }

    pub fn load_stream(path: &str) -> Result<Self, AudioError> {
        let bytes = read_file(path)?;
        let wav = parse_wav(&bytes)?;
        Ok(Self {
            channels: wav.channels,
            sample_rate: wav.sample_rate,
            frames: wav.frames,
            storage: AudioStorage::Stream,
            path: path.to_string(),
            pcm: Vec::new(),
            loop_begin_frame: 0,
            loop_end_frame: 0,
        })
    }

    pub fn probe(path: &str) -> Result<AudioClipInfo, AudioError> {
        let bytes = read_file(path)?;
        let wav = parse_wav(&bytes)?;
        Ok(AudioClipInfo {
            channels: wav.channels,
            sample_rate: wav.sample_rate,
            frames: wav.frames,
        })
    }

    #[must_use]
    pub fn from_pcm(pcm: Vec<f32>, channels: u32, sample_rate: u32) -> Self {
        let frames = if channels == 0 {
            0
        } else {
            (pcm.len() / channels as usize) as u64
        };
        Self {
            channels,
            sample_rate: if sample_rate == 0 {
                kAudioSampleRate
            } else {
                sample_rate
            },
            frames,
            storage: AudioStorage::Resident,
            path: String::new(),
            pcm,
            loop_begin_frame: 0,
            loop_end_frame: 0,
        }
    }

    #[must_use]
    pub fn channels(&self) -> u32 {
        self.channels
    }

    #[must_use]
    pub fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    #[must_use]
    pub fn frames(&self) -> u64 {
        self.frames
    }

    #[must_use]
    pub fn storage(&self) -> AudioStorage {
        self.storage
    }

    #[must_use]
    pub fn valid(&self) -> bool {
        self.frames > 0 && self.channels > 0
    }

    #[must_use]
    pub fn is_stream(&self) -> bool {
        self.storage == AudioStorage::Stream
    }

    #[must_use]
    pub fn path(&self) -> &str {
        &self.path
    }

    #[must_use]
    pub fn pcm(&self) -> &[f32] {
        &self.pcm
    }

    #[must_use]
    pub fn resident_bytes(&self) -> usize {
        self.pcm.len() * 4
    }

    #[must_use]
    pub fn loop_begin_frame(&self) -> u32 {
        self.loop_begin_frame
    }

    #[must_use]
    pub fn loop_end_frame(&self) -> u32 {
        self.loop_end_frame
    }

    pub fn set_loop_frames(&mut self, begin: u32, end: u32) {
        self.loop_begin_frame = begin;
        self.loop_end_frame = end;
    }

    /// Reads one interleaved frame as stereo; mono duplicates to both.
    #[must_use]
    pub fn read_frame(&self, frame: u64) -> Option<(f32, f32)> {
        if frame >= self.frames || self.channels == 0 {
            return None;
        }
        let base = frame as usize * self.channels as usize;
        if self.channels == 1 {
            let value = *self.pcm.get(base)?;
            Some((value, value))
        } else {
            Some((*self.pcm.get(base)?, *self.pcm.get(base + 1)?))
        }
    }
}

pub struct AudioClipStore {
    entries: Vec<(String, AudioClip)>,
    resident_bytes: usize,
}

impl Default for AudioClipStore {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioClipStore {
    #[must_use]
    pub fn new() -> Self {
        Self {
            entries: Vec::new(),
            resident_bytes: 0,
        }
    }

    fn can_admit(&self, bytes: usize) -> bool {
        bytes <= kAudioMaxResidentClipBytes
            && self.resident_bytes + bytes <= kAudioResidentBudgetBytes
    }

    pub fn load(&mut self, uri: &str, storage: AudioStorage) -> Result<&AudioClip, AudioError> {
        if let Some(index) = self
            .entries
            .iter()
            .position(|(entry_uri, _)| entry_uri == uri)
        {
            return Ok(&self.entries[index].1);
        }
        let info = AudioClip::probe(uri)?;
        let wants_stream = match storage {
            AudioStorage::Stream => true,
            AudioStorage::Resident => false,
            AudioStorage::Auto => {
                let seconds = info.frames as f64 / info.sample_rate.max(1) as f64;
                seconds > 5.0
                    || (info.frames * u64::from(info.channels) * 4) as usize
                        > kAudioMaxResidentClipBytes
            }
        };
        let clip = if wants_stream {
            AudioClip::load_stream(uri)?
        } else {
            AudioClip::load_resident(uri)?
        };
        let bytes = clip.resident_bytes();
        if !clip.is_stream() && !self.can_admit(bytes) {
            return Err(AudioError::BudgetExceeded);
        }
        self.resident_bytes += bytes;
        self.entries.push((uri.to_string(), clip));
        Ok(&self.entries.last().unwrap().1)
    }

    #[must_use]
    pub fn find(&self, uri: &str) -> Option<&AudioClip> {
        self.entries
            .iter()
            .find(|(entry_uri, _)| entry_uri == uri)
            .map(|entry| &entry.1)
    }

    pub fn adopt(&mut self, uri: impl Into<String>, clip: AudioClip) {
        let uri = uri.into();
        self.resident_bytes += clip.resident_bytes();
        self.entries.push((uri, clip));
    }

    pub fn clear(&mut self) {
        self.entries.clear();
        self.resident_bytes = 0;
    }

    #[must_use]
    pub fn size(&self) -> usize {
        self.entries.len()
    }

    #[must_use]
    pub fn resident_bytes(&self) -> usize {
        self.resident_bytes
    }

    #[must_use]
    pub fn stream_bytes(&self) -> usize {
        self.entries
            .iter()
            .filter(|(_, clip)| clip.is_stream())
            .map(|(_, clip)| (clip.frames() * u64::from(clip.channels) * 4) as usize)
            .sum()
    }
}
