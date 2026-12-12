//! Obfuscating packer for whale data payloads.
//!
//! Format `WHLPACK1`:
//! - magic `WHLPACK1` (8 bytes)
//! - u64le seed (keystream seed; stored in the clear so the unpacker
//!   needs no side channel — the obfuscation targets casual inspection,
//!   not a determined analyst with the unpacker in hand)
//! - u64le original length
//! - u64le transformed length (after RLE, before XOR)
//! - payload: PackBits-style RLE, then XOR with a splitmix64 keystream
//!
//! PackBits tokens: control byte `n < 128` copies the next `n + 1`
//! literal bytes; control byte `n >= 128` repeats the next byte
//! `n - 128 + 3` times (runs of 3..=130).

const MAGIC: &[u8; 8] = b"WHLPACK1";
const HEADER_LEN: usize = 8 + 8 + 8 + 8;

fn splitmix64_next(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

fn keystream(seed: u64, len: usize) -> Vec<u8> {
    let mut state = seed;
    let mut out = Vec::with_capacity(len);
    while out.len() < len {
        let word = splitmix64_next(&mut state);
        out.extend_from_slice(&word.to_le_bytes());
    }
    out.truncate(len);
    out
}

fn xor_bytes(data: &mut [u8], seed: u64) {
    let stream = keystream(seed, data.len());
    for (byte, key) in data.iter_mut().zip(stream.iter()) {
        *byte ^= key;
    }
}

/// PackBits-style RLE with run threshold 3 and max token span 130.
fn rle_encode(input: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(input.len() + input.len() / 128 + 1);
    let mut i = 0usize;
    while i < input.len() {
        // Measure the run at i (capped at 130).
        let mut run = 1usize;
        while i + run < input.len() && run < 130 && input[i + run] == input[i] {
            run += 1;
        }
        if run >= 3 {
            out.push(128 + (run as u8 - 3));
            out.push(input[i]);
            i += run;
            continue;
        }
        // Literal block: extend until a run of >= 3 starts or 128 bytes.
        let start = i;
        while i < input.len() && i - start < 128 {
            let ahead = i + 1 < input.len() && i + 2 < input.len();
            if ahead && input[i + 1] == input[i] && input[i + 2] == input[i] {
                break;
            }
            i += 1;
        }
        let literals = &input[start..i];
        out.push((literals.len() - 1) as u8);
        out.extend_from_slice(literals);
    }
    out
}

fn rle_decode(input: &[u8], expected_len: usize) -> Option<Vec<u8>> {
    let mut out = Vec::with_capacity(expected_len);
    let mut i = 0usize;
    while i < input.len() {
        let control = input[i];
        i += 1;
        if control < 128 {
            let count = control as usize + 1;
            if i + count > input.len() {
                return None;
            }
            out.extend_from_slice(&input[i..i + count]);
            i += count;
        } else {
            if i >= input.len() {
                return None;
            }
            let byte = input[i];
            i += 1;
            let count = (control - 128) as usize + 3;
            out.extend(std::iter::repeat_n(byte, count));
        }
        if out.len() > expected_len {
            return None;
        }
    }
    if out.len() == expected_len {
        Some(out)
    } else {
        None
    }
}

/// Packs `input` with the given keystream seed. The seed is stored in
/// the header; anyone with this crate can unpack — this layers
/// obfuscation (no plaintext at rest), not cryptographic secrecy.
pub fn pack_bytes(input: &[u8], seed: u64) -> Vec<u8> {
    let transformed = rle_encode(input);
    let mut payload = transformed.clone();
    xor_bytes(&mut payload, seed);

    let mut out = Vec::with_capacity(HEADER_LEN + payload.len());
    out.extend_from_slice(MAGIC);
    out.extend_from_slice(&seed.to_le_bytes());
    out.extend_from_slice(&(input.len() as u64).to_le_bytes());
    out.extend_from_slice(&(transformed.len() as u64).to_le_bytes());
    out.extend_from_slice(&payload);
    out
}

/// Reverses [`pack_bytes`]. Returns `None` on any malformed input.
pub fn unpack_bytes(packed: &[u8]) -> Option<Vec<u8>> {
    if packed.len() < HEADER_LEN || &packed[0..8] != MAGIC {
        return None;
    }
    let seed = u64::from_le_bytes(packed[8..16].try_into().ok()?);
    let original_len = u64::from_le_bytes(packed[16..24].try_into().ok()?) as usize;
    let transformed_len = u64::from_le_bytes(packed[24..32].try_into().ok()?) as usize;
    let payload = &packed[HEADER_LEN..];
    if payload.len() != transformed_len {
        return None;
    }
    let mut transformed = payload.to_vec();
    xor_bytes(&mut transformed, seed);
    rle_decode(&transformed, original_len)
}

/// Default seed for interactive use: time + pid, run through splitmix.
pub fn random_seed() -> u64 {
    use std::time::{SystemTime, UNIX_EPOCH};
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0);
    let mut state = nanos ^ ((std::process::id() as u64) << 32) ^ 0x9E37_79B9_7F4A_7C15;
    splitmix64_next(&mut state)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn roundtrip(input: &[u8]) {
        let packed = pack_bytes(input, 0x1234_5678_9ABC_DEF0);
        assert_eq!(&packed[0..8], MAGIC);
        if !input.is_empty() {
            assert_ne!(&packed[HEADER_LEN..], input);
        }
        assert_eq!(unpack_bytes(&packed).as_deref(), Some(input));
    }

    #[test]
    fn empty_and_single_byte() {
        roundtrip(b"");
        roundtrip(b"x");
        roundtrip(b"ab");
    }

    #[test]
    fn runs_and_literals() {
        roundtrip(b"aaaaabbbbbccdddddddddddddddd");
        roundtrip(b"abcabcabcabcabcabc");
        roundtrip(&[7u8; 300]);
        roundtrip(&[1, 1, 2, 2, 3, 3, 3, 4, 4, 4, 4]);
    }

    #[test]
    fn binary_and_long_inputs() {
        let mut data: Vec<u8> = (0..100_000u32).map(|i| (i % 251) as u8).collect();
        data.extend_from_slice(&[0xEE; 5000]);
        roundtrip(&data);
    }

    #[test]
    fn rejects_garbage() {
        assert_eq!(unpack_bytes(b""), None);
        assert_eq!(unpack_bytes(b"WHLPACK1short"), None);
        let mut packed = pack_bytes(b"hello world hello", 42);
        packed[4] = b'X';
        assert_eq!(unpack_bytes(&packed), None);
        let mut truncated = pack_bytes(b"hello world hello", 42);
        truncated.pop();
        assert_eq!(unpack_bytes(&truncated), None);
    }

    #[test]
    fn different_seeds_produce_different_payloads() {
        let a = pack_bytes(b"same input same input", 1);
        let b = pack_bytes(b"same input same input", 2);
        assert_ne!(a, b);
        assert_eq!(unpack_bytes(&a).unwrap(), b"same input same input");
        assert_eq!(unpack_bytes(&b).unwrap(), b"same input same input");
    }
}
