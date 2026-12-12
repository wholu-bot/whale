//! Explicit little-endian bit stream. Ported from `NetBitStream.h`.
//! Readers are bounds-checked with a sticky error flag; the varint readers
//! reject overlong/overflowing encodings exactly like the C++ versions.

#[derive(Clone, Debug, Default)]
pub struct BitWriter {
    data: Vec<u8>,
}

impl BitWriter {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    #[must_use]
    pub fn size(&self) -> usize {
        self.data.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    #[must_use]
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    pub fn take(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.data)
    }

    pub fn write_u8(&mut self, value: u8) {
        self.data.push(value);
    }

    pub fn write_u16(&mut self, value: u16) {
        self.data.extend_from_slice(&value.to_le_bytes());
    }

    pub fn write_u32(&mut self, value: u32) {
        self.data.extend_from_slice(&value.to_le_bytes());
    }

    pub fn write_u64(&mut self, value: u64) {
        self.data.extend_from_slice(&value.to_le_bytes());
    }

    pub fn write_i16(&mut self, value: i16) {
        self.write_u16(value as u16);
    }

    pub fn write_i32(&mut self, value: i32) {
        self.write_u32(value as u32);
    }

    /// Unsigned LEB128, canonical shortest form.
    pub fn write_varint(&mut self, mut value: u32) {
        while value >= 0x80 {
            self.data.push((value as u8 & 0x7F) | 0x80);
            value >>= 7;
        }
        self.data.push(value as u8);
    }

    pub fn write_varint64(&mut self, mut value: u64) {
        while value >= 0x80 {
            self.data.push((value as u8 & 0x7F) | 0x80);
            value >>= 7;
        }
        self.data.push(value as u8);
    }

    pub fn write_bytes(&mut self, bytes: &[u8]) {
        self.data.extend_from_slice(bytes);
    }

    pub fn clear(&mut self) {
        self.data.clear();
    }
}

#[derive(Clone, Debug)]
pub struct BitReader<'a> {
    data: &'a [u8],
    offset: usize,
    ok: bool,
}

impl<'a> BitReader<'a> {
    #[must_use]
    pub fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            offset: 0,
            ok: true,
        }
    }

    #[must_use]
    pub fn offset(&self) -> usize {
        self.offset
    }

    #[must_use]
    pub fn remaining(&self) -> usize {
        self.data.len().saturating_sub(self.offset)
    }

    #[must_use]
    pub fn at_end(&self) -> bool {
        self.offset >= self.data.len()
    }

    #[must_use]
    pub fn ok(&self) -> bool {
        self.ok
    }

    pub fn fail(&mut self) {
        self.ok = false;
    }

    fn require(&mut self, count: usize) -> bool {
        if !self.ok || self.remaining() < count {
            self.ok = false;
            return false;
        }
        true
    }

    pub fn read_u8(&mut self) -> Option<u8> {
        if !self.require(1) {
            return None;
        }
        let value = self.data[self.offset];
        self.offset += 1;
        Some(value)
    }

    pub fn read_u16(&mut self) -> Option<u16> {
        if !self.require(2) {
            return None;
        }
        let value = u16::from_le_bytes([self.data[self.offset], self.data[self.offset + 1]]);
        self.offset += 2;
        Some(value)
    }

    pub fn read_u32(&mut self) -> Option<u32> {
        if !self.require(4) {
            return None;
        }
        let slice: [u8; 4] = self.data[self.offset..self.offset + 4].try_into().ok()?;
        self.offset += 4;
        Some(u32::from_le_bytes(slice))
    }

    pub fn read_u64(&mut self) -> Option<u64> {
        let low = self.read_u32()?;
        let high = self.read_u32()?;
        Some(u64::from(low) | (u64::from(high) << 32))
    }

    pub fn read_i16(&mut self) -> Option<i16> {
        self.read_u16().map(|value| value as i16)
    }

    pub fn read_i32(&mut self) -> Option<i32> {
        self.read_u32().map(|value| value as i32)
    }

    pub fn read_varint(&mut self) -> Option<u32> {
        let mut result = 0u32;
        let mut shift = 0u32;
        while shift < 35 {
            let byte = self.read_u8()?;
            if shift == 28 && (byte & 0xF0) != 0 {
                self.fail();
                return None;
            }
            result |= u32::from(byte & 0x7F) << shift;
            if byte & 0x80 == 0 {
                return Some(result);
            }
            shift += 7;
        }
        self.fail();
        None
    }

    pub fn read_varint64(&mut self) -> Option<u64> {
        let mut result = 0u64;
        let mut shift = 0u32;
        while shift < 70 {
            let byte = self.read_u8()?;
            if shift == 63 && byte > 1 {
                self.fail();
                return None;
            }
            result |= u64::from(byte & 0x7F) << shift;
            if byte & 0x80 == 0 {
                return Some(result);
            }
            shift += 7;
        }
        self.fail();
        None
    }

    pub fn read_bytes(&mut self, destination: &mut [u8]) -> bool {
        if !self.require(destination.len()) {
            return false;
        }
        destination.copy_from_slice(&self.data[self.offset..self.offset + destination.len()]);
        self.offset += destination.len();
        true
    }

    pub fn take(&mut self, count: usize) -> Option<&'a [u8]> {
        if !self.require(count) {
            return None;
        }
        let slice = &self.data[self.offset..self.offset + count];
        self.offset += count;
        Some(slice)
    }
}
