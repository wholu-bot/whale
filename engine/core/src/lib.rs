//! Port of the page codec in `engine/core/{include/whale/terrain/PagedHeightfield.h,
//! src/PagedHeightfield.cpp}` and of the worker queues in `PageStreamer.*` /
//! `AsyncPageSaver.*`.
//!
//! The C++ streamer coordinates workers with a mutex, condition variables and
//! raw callback objects that can destroy the streamer mid-callback. Here the
//! queue is `std::sync::mpsc`, results carry a monotonic sequence, and a commit
//! drains them on the caller's thread in that exact order. A worker never
//! touches the caller's heightfield.

#![deny(unsafe_code)]
#![allow(non_upper_case_globals)]

pub mod ffi;

use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, mpsc};

pub const kHeightPageQuads: u32 = 64;
pub const kHeightPageSamplesPerSide: u32 = kHeightPageQuads + 1;
pub const kHeightPageSampleCount: usize =
    (kHeightPageSamplesPerSide * kHeightPageSamplesPerSide) as usize;
pub const kHeightPageMagic: u32 = 0x504C_4845; // "EHLP"
pub const kHeightPageFormatVersion: u16 = 1;
pub const kHeightPageHeaderBytes: usize = 52;
pub const kHeightPageEncodedBytes: usize = kHeightPageHeaderBytes + kHeightPageSampleCount * 4;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PageKey {
    pub level: u32,
    pub x: i32,
    pub z: i32,
}

/// Hash of a page key, mirroring the C++ `PageKeyHash` functor exactly
/// (wrapping mixes of the three fields, then a final xorshift).
#[must_use]
pub fn page_key_hash(key: &PageKey) -> u64 {
    let mut value = u64::from(key.level).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    value ^= u64::from(key.x as u32).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
    value ^= u64::from(key.z as u32).wrapping_mul(0x1656_67B1_9E37_79F9);
    value ^= value >> 29;
    value
}

fn fnv1a(state: u64, bytes: &[u8]) -> u64 {
    let mut state = state;
    for byte in bytes {
        state ^= u64::from(*byte);
        state = state.wrapping_mul(0x0010_0000_01b3);
    }
    state
}

fn put_u16(out: &mut Vec<u8>, value: u16) {
    out.extend_from_slice(&value.to_le_bytes());
}
fn put_u32(out: &mut Vec<u8>, value: u32) {
    out.extend_from_slice(&value.to_le_bytes());
}
fn put_i32(out: &mut Vec<u8>, value: i32) {
    out.extend_from_slice(&value.to_le_bytes());
}
fn put_u64(out: &mut Vec<u8>, value: u64) {
    out.extend_from_slice(&value.to_le_bytes());
}
fn put_f32(out: &mut Vec<u8>, value: f32) {
    out.extend_from_slice(&value.to_bits().to_le_bytes());
}

struct Reader<'a> {
    bytes: &'a [u8],
    cursor: usize,
}

impl Reader<'_> {
    fn take(&mut self, count: usize) -> Option<&[u8]> {
        let end = self.cursor.checked_add(count)?;
        let slice = self.bytes.get(self.cursor..end)?;
        self.cursor = end;
        Some(slice)
    }

    fn u16(&mut self) -> Option<u16> {
        let bytes = self.take(2)?;
        Some(u16::from_le_bytes([bytes[0], bytes[1]]))
    }

    fn u32(&mut self) -> Option<u32> {
        let bytes = self.take(4)?;
        Some(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    }

    fn i32(&mut self) -> Option<i32> {
        self.u32().map(|value| value as i32)
    }

    fn u64(&mut self) -> Option<u64> {
        let bytes = self.take(8)?;
        Some(u64::from_le_bytes([
            bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
        ]))
    }

    fn f32(&mut self) -> Option<f32> {
        self.u32().map(f32::from_bits)
    }
}

#[derive(Clone, Debug)]
pub struct HeightPage {
    pub key: PageKey,
    pub quads: u32,
    pub spacing: f32,
    pub size_meters: f32,
    pub origin_x: f32,
    pub origin_z: f32,
    pub min_height: f32,
    pub max_height: f32,
    pub content_hash: u64,
    pub samples: Box<[f32; kHeightPageSampleCount]>,
}

impl Default for HeightPage {
    fn default() -> Self {
        Self {
            key: PageKey::default(),
            quads: kHeightPageQuads,
            spacing: 1.0,
            size_meters: 0.0,
            origin_x: 0.0,
            origin_z: 0.0,
            min_height: 0.0,
            max_height: 0.0,
            content_hash: 0,
            samples: Box::new([0.0; kHeightPageSampleCount]),
        }
    }
}

impl HeightPage {
    #[must_use]
    pub fn at(&self, x: u32, z: u32) -> f32 {
        let cx = x.min(kHeightPageSamplesPerSide - 1);
        let cz = z.min(kHeightPageSamplesPerSide - 1);
        self.samples[(cz * kHeightPageSamplesPerSide + cx) as usize]
    }

    /// FNV-1a over the little-endian bytes of every non-padding field, matching
    /// `hash_page_payload` in the C++ source field for field.
    #[must_use]
    pub fn compute_content_hash(&self) -> u64 {
        let mut state = 0xcbf2_9ce4_8422_2325;
        let mut scratch = Vec::with_capacity(8);
        for value in [
            self.key.level,
            self.key.x as u32,
            self.key.z as u32,
            self.quads,
        ] {
            scratch.clear();
            put_u32(&mut scratch, value);
            state = fnv1a(state, &scratch);
        }
        for value in [
            self.spacing,
            self.size_meters,
            self.origin_x,
            self.origin_z,
            self.min_height,
            self.max_height,
        ] {
            scratch.clear();
            put_f32(&mut scratch, value);
            state = fnv1a(state, &scratch);
        }
        scratch.clear();
        for value in self.samples.iter() {
            put_f32(&mut scratch, *value);
        }
        fnv1a(state, &scratch)
    }

    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(kHeightPageEncodedBytes);
        put_u32(&mut out, kHeightPageMagic);
        put_u16(&mut out, kHeightPageFormatVersion);
        put_u16(&mut out, self.quads as u16);
        put_u32(&mut out, self.key.level);
        put_i32(&mut out, self.key.x);
        put_i32(&mut out, self.key.z);
        put_f32(&mut out, self.spacing);
        put_f32(&mut out, self.size_meters);
        put_f32(&mut out, self.origin_x);
        put_f32(&mut out, self.origin_z);
        put_f32(&mut out, self.min_height);
        put_f32(&mut out, self.max_height);
        put_u64(&mut out, self.content_hash);
        for value in self.samples.iter() {
            put_f32(&mut out, *value);
        }
        out
    }

    /// Rejects wrong size, bad magic/version, bad dimensions, non-finite
    /// headers/samples and a content hash mismatch, exactly like C++.
    #[must_use]
    pub fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() != kHeightPageEncodedBytes {
            return None;
        }
        let mut reader = Reader { bytes, cursor: 0 };
        if reader.u32()? != kHeightPageMagic || reader.u16()? != kHeightPageFormatVersion {
            return None;
        }
        let quads = reader.u16()?;
        if quads != kHeightPageQuads as u16 {
            return None;
        }
        let mut page = Self {
            quads: u32::from(quads),
            ..Self::default()
        };
        page.key.level = reader.u32()?;
        page.key.x = reader.i32()?;
        page.key.z = reader.i32()?;
        page.spacing = reader.f32()?;
        page.size_meters = reader.f32()?;
        page.origin_x = reader.f32()?;
        page.origin_z = reader.f32()?;
        page.min_height = reader.f32()?;
        page.max_height = reader.f32()?;
        page.content_hash = reader.u64()?;
        let finite_header = [
            page.spacing,
            page.size_meters,
            page.origin_x,
            page.origin_z,
            page.min_height,
            page.max_height,
        ]
        .iter()
        .all(|value| value.is_finite());
        if !finite_header
            || !page.spacing.is_finite()
            || page.spacing <= 0.0
            || page.size_meters < 0.0
        {
            return None;
        }
        for sample in page.samples.iter_mut() {
            *sample = reader.f32()?;
        }
        if reader.cursor != bytes.len() || !page.samples.iter().all(|value| value.is_finite()) {
            return None;
        }
        if page.compute_content_hash() != page.content_hash {
            return None;
        }
        Some(page)
    }
}

/// Storage seam for both worker directions. A real engine adapter reads/writes
/// files; tests use an in-memory map.
pub trait PageProvider: Send + Sync + 'static {
    fn read_page(&self, key: PageKey) -> Option<Vec<u8>>;
    fn write_page(&self, key: PageKey, bytes: &[u8]) -> bool;
}

#[derive(Debug, Default, Clone, Copy)]
pub struct PageStreamStats {
    pub requests_issued: u32,
    pub requests_deduplicated: u32,
    pub requests_rejected: u32,
    pub commits: u32,
    pub cancelled: u32,
    pub failures: u32,
    pub queued: u32,
    pub in_flight: u32,
    pub ready: u32,
}

#[derive(Clone, Copy)]
pub struct PageStreamConfig {
    pub worker_count: u32,
    pub max_in_flight: u32,
    pub max_request_budget: u32,
    pub max_commit_budget: u32,
}

impl Default for PageStreamConfig {
    fn default() -> Self {
        Self {
            worker_count: 2,
            max_in_flight: 64,
            max_request_budget: 96,
            max_commit_budget: 32,
        }
    }
}

struct Job {
    key: PageKey,
    sequence: u64,
}

struct WorkerResult {
    key: PageKey,
    sequence: u64,
    page: Option<HeightPage>,
}

/// Asynchronous page decode with deterministic in-sequence commit.
pub struct AsyncPageStreamer {
    _provider: Arc<dyn PageProvider>,
    config: PageStreamConfig,
    sender: mpsc::Sender<Job>,
    results: mpsc::Receiver<WorkerResult>,
    next_sequence: Arc<AtomicU64>,
    queued: Arc<AtomicU64>,
    in_flight: Arc<AtomicU64>,
    issued: HashSet<PageKey>,
    pending_sequences: HashMap<PageKey, u64>,
    cancelled: HashSet<u64>,
    failed: HashSet<PageKey>,
    ready: BTreeMap<u64, WorkerResult>,
    next_commit_sequence: u64,
    installed: HashSet<PageKey>,
    stats: PageStreamStats,
}

impl AsyncPageStreamer {
    #[must_use]
    pub fn new(provider: Arc<dyn PageProvider>, config: PageStreamConfig) -> Self {
        let (sender, receiver) = mpsc::channel::<Job>();
        let (result_sender, results) = mpsc::channel::<WorkerResult>();
        let issued = Arc::new(AtomicU64::new(0));
        let in_flight = Arc::new(AtomicU64::new(0));
        let receiver = Arc::new(Mutex::new(receiver));
        for _ in 0..config.worker_count.max(1) {
            let receiver = Arc::clone(&receiver);
            let result_sender = result_sender.clone();
            let provider = Arc::clone(&provider);
            std::thread::spawn(move || {
                loop {
                    let job = {
                        let guard = receiver.lock().expect("worker queue poisoned");
                        match guard.recv() {
                            Ok(job) => job,
                            Err(_) => break,
                        }
                    };
                    let page = provider
                        .read_page(job.key)
                        .and_then(|bytes| HeightPage::decode(&bytes))
                        .filter(|page| page.key == job.key);
                    let _ = result_sender.send(WorkerResult {
                        key: job.key,
                        sequence: job.sequence,
                        page,
                    });
                }
            });
        }
        Self {
            _provider: provider,
            config,
            sender,
            results,
            next_sequence: Arc::new(AtomicU64::new(1)),
            queued: issued,
            in_flight,
            issued: HashSet::new(),
            pending_sequences: HashMap::new(),
            cancelled: HashSet::new(),
            failed: HashSet::new(),
            ready: BTreeMap::new(),
            next_commit_sequence: 1,
            installed: HashSet::new(),
            stats: PageStreamStats::default(),
        }
    }

    /// Queues one page. Duplicates, resident pages, failed keys and a full
    /// in-flight budget are refused exactly like the C++ streamer.
    pub fn request(&mut self, key: PageKey) -> bool {
        let in_flight =
            self.queued.load(Ordering::Relaxed) + self.in_flight.load(Ordering::Relaxed);
        if self.installed.contains(&key)
            || self.issued.contains(&key)
            || self.failed.contains(&key)
            || in_flight >= u64::from(self.config.max_in_flight)
        {
            self.stats.requests_rejected += 1;
            return false;
        }
        let sequence = self.next_sequence.fetch_add(1, Ordering::Relaxed);
        self.issued.insert(key);
        self.pending_sequences.insert(key, sequence);
        self.queued.fetch_add(1, Ordering::Relaxed);
        let _ = self.sender.send(Job { key, sequence });
        self.stats.requests_issued += 1;
        true
    }

    /// Cancels every queued or in-flight key not in `active`.
    pub fn cancel_outside(&mut self, active: &[PageKey]) -> u32 {
        let active: HashSet<PageKey> = active.iter().copied().collect();
        let pending: Vec<(PageKey, u64)> = self
            .issued
            .iter()
            .map(|key| (*key, *self.pending_sequences.get(key).unwrap_or(&0)))
            .collect();
        let mut count = 0;
        for (key, sequence) in pending {
            if !active.contains(&key) && !self.installed.contains(&key) {
                self.cancelled.insert(sequence);
                count += 1;
            }
        }
        count
    }

    /// Installs up to `budget` decoded pages in request-sequence order.
    pub fn commit(&mut self, budget: u32, install: &mut impl FnMut(HeightPage)) -> u32 {
        self.drain_results();
        let budget = budget.min(self.config.max_commit_budget);
        let mut committed = 0;
        while committed < budget {
            // Strict head-of-line order: a later page that finished decoding
            // early must wait for every earlier request to commit first.
            let Some(result) = self.ready.remove(&self.next_commit_sequence) else {
                break;
            };
            self.next_commit_sequence += 1;
            let sequence = result.sequence;
            self.in_flight.fetch_sub(1, Ordering::AcqRel);
            self.issued.remove(&result.key);
            self.pending_sequences.remove(&result.key);
            if self.cancelled.remove(&sequence) {
                self.stats.cancelled += 1;
                continue;
            }
            match result.page {
                Some(page) => {
                    self.installed.insert(result.key);
                    install(page);
                    self.stats.commits += 1;
                    committed += 1;
                }
                None => {
                    self.failed.insert(result.key);
                    self.stats.failures += 1;
                }
            }
        }
        committed
    }

    fn drain_results(&mut self) {
        while let Ok(result) = self.results.try_recv() {
            self.queued.fetch_sub(1, Ordering::AcqRel);
            self.in_flight.fetch_add(1, Ordering::AcqRel);
            self.ready.insert(result.sequence, result);
        }
    }

    pub fn stats(&self) -> PageStreamStats {
        let mut stats = self.stats;
        stats.queued = self.queued.load(Ordering::Relaxed) as u32;
        stats.in_flight = self.in_flight.load(Ordering::Relaxed) as u32;
        stats.ready = self.ready.len() as u32;
        stats
    }

    pub fn clear_failed_load(&mut self, key: PageKey) {
        self.failed.remove(&key);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex as StdMutex;

    #[derive(Default)]
    struct MemoryProvider {
        pages: StdMutex<HashMap<PageKey, Vec<u8>>>,
    }

    impl PageProvider for MemoryProvider {
        fn read_page(&self, key: PageKey) -> Option<Vec<u8>> {
            self.pages.lock().unwrap().get(&key).cloned()
        }

        fn write_page(&self, key: PageKey, bytes: &[u8]) -> bool {
            self.pages.lock().unwrap().insert(key, bytes.to_vec());
            true
        }
    }

    fn page(key: PageKey) -> HeightPage {
        let mut page = HeightPage {
            key,
            spacing: 1.0,
            size_meters: 64.0,
            min_height: -1.0,
            max_height: 3.0,
            ..HeightPage::default()
        };
        for (index, sample) in page.samples.iter_mut().enumerate() {
            *sample = index as f32 * 0.001;
        }
        page.content_hash = page.compute_content_hash();
        page
    }

    #[test]
    fn page_codec_round_trips_and_rejects_corruption() {
        let original = page(PageKey {
            level: 2,
            x: -3,
            z: 7,
        });
        let bytes = original.encode();
        assert_eq!(bytes.len(), kHeightPageEncodedBytes);
        let decoded = HeightPage::decode(&bytes).unwrap();
        assert_eq!(decoded.key, original.key);
        assert_eq!(decoded.content_hash, original.content_hash);
        assert_eq!(decoded.at(64, 64), original.at(64, 64));
        assert_eq!(decoded.encode(), bytes);

        let mut bad = bytes.clone();
        bad[13] ^= 0xFF; // corrupt a sample payload byte
        assert!(HeightPage::decode(&bad).is_none());
        let mut bad_magic = bytes.clone();
        bad_magic[0] = 0;
        assert!(HeightPage::decode(&bad_magic).is_none());
        assert!(HeightPage::decode(&bytes[..bytes.len() - 1]).is_none());
    }

    #[test]
    fn decode_rejects_non_finite_header_and_samples() {
        let mut original = page(PageKey::default());
        original.spacing = f32::NAN;
        let bytes = original.encode();
        assert!(HeightPage::decode(&bytes).is_none());
        let mut original = page(PageKey::default());
        original.content_hash = original.compute_content_hash();
        let mut bytes = original.encode();
        // First sample starts after the 52-byte header.
        bytes[52..56].copy_from_slice(&f32::INFINITY.to_bits().to_le_bytes());
        assert!(HeightPage::decode(&bytes).is_none());
    }

    #[test]
    fn streamer_commits_in_request_order() {
        let provider = Arc::new(MemoryProvider::default());
        for index in 0..8i32 {
            let key = PageKey {
                level: 0,
                x: index,
                z: 0,
            };
            provider.write_page(key, &page(key).encode());
        }
        let mut streamer = AsyncPageStreamer::new(
            provider,
            PageStreamConfig {
                worker_count: 3,
                ..PageStreamConfig::default()
            },
        );
        for index in 0..8i32 {
            assert!(streamer.request(PageKey {
                level: 0,
                x: index,
                z: 0
            }));
        }
        let mut installed = Vec::new();
        let mut total = 0;
        loop {
            let count = streamer.commit(8, &mut |page| installed.push(page.key.x));
            total += count;
            if total == 8 {
                break;
            }
            std::thread::yield_now();
        }
        assert_eq!(installed, (0..8).collect::<Vec<_>>());
        assert_eq!(streamer.stats().failures, 0);
    }

    #[test]
    fn missing_page_is_latched_and_can_be_cleared() {
        let provider = Arc::new(MemoryProvider::default());
        let key = PageKey {
            level: 0,
            x: 42,
            z: 0,
        };
        let mut streamer = AsyncPageStreamer::new(provider.clone(), PageStreamConfig::default());
        assert!(streamer.request(key));
        let mut installed = Vec::new();
        loop {
            streamer.commit(8, &mut |page| installed.push(page.key));
            if streamer.stats().failures > 0 {
                break;
            }
            std::thread::yield_now();
        }
        assert!(!streamer.request(key)); // failed key is latched
        streamer.clear_failed_load(key);
        provider.write_page(key, &page(key).encode());
        assert!(streamer.request(key));
        loop {
            if streamer.commit(8, &mut |page| installed.push(page.key)) > 0 {
                break;
            }
            std::thread::yield_now();
        }
        assert!(installed.contains(&key));
    }
}
