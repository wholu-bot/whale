//! Stable FNV-1a hashing. Ported from `MaterialHash.h`.
//! Native integers are hashed as little-endian bytes, matching the C++
//! `hash_u64`/`hash_u32` byte-by-byte walk on the supported hosts.

pub const kMaterialHashOffset: u64 = 14695981039346656037;
pub const kMaterialHashPrime: u64 = 1099511628211;

#[must_use]
pub fn hash_bytes(seed: u64, bytes: &[u8]) -> u64 {
    bytes.iter().fold(seed, |hash, byte| {
        (hash ^ u64::from(*byte)).wrapping_mul(kMaterialHashPrime)
    })
}

#[must_use]
pub fn hash_u64(seed: u64, value: u64) -> u64 {
    hash_bytes(seed, &value.to_le_bytes())
}

#[must_use]
pub fn hash_u32(seed: u64, value: u32) -> u64 {
    hash_bytes(seed, &value.to_le_bytes())
}

#[must_use]
pub fn hash_f32(seed: u64, value: f32) -> u64 {
    hash_u32(seed, value.to_bits())
}

#[must_use]
pub fn hash_string(seed: u64, text: &str) -> u64 {
    hash_bytes(hash_u64(seed, text.len() as u64), text.as_bytes())
}

#[must_use]
pub fn hash_bool(seed: u64, value: bool) -> u64 {
    hash_u32(seed, u32::from(value))
}
