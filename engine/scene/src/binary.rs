//! Explicit little-endian binary writer/reader, ported from
//! `BinaryStream.h` (no padding, f32 by bit pattern). Bulk numeric arrays
//! emit the identical byte sequence to the per-element loop, so this port
//! always uses the per-element path.

pub struct BinaryWriter {
    data: Vec<u8>,
}
impl Default for BinaryWriter {
    fn default() -> Self {
        Self::new()
    }
}
impl BinaryWriter {
    pub fn new() -> Self {
        Self { data: Vec::new() }
    }
    pub fn size(&self) -> usize {
        self.data.len()
    }
    pub fn data(&self) -> &[u8] {
        &self.data
    }
    pub fn into_data(self) -> Vec<u8> {
        self.data
    }
    pub fn write_u8(&mut self, v: u8) {
        self.data.push(v);
    }
    pub fn write_u16(&mut self, v: u16) {
        self.data.extend_from_slice(&v.to_le_bytes());
    }
    pub fn write_u32(&mut self, v: u32) {
        self.data.extend_from_slice(&v.to_le_bytes());
    }
    pub fn write_u64(&mut self, v: u64) {
        self.data.extend_from_slice(&v.to_le_bytes());
    }
    pub fn write_i32(&mut self, v: i32) {
        self.write_u32(v as u32);
    }
    pub fn write_f32(&mut self, v: f32) {
        self.write_u32(v.to_bits());
    }
    pub fn write_bytes(&mut self, bytes: &[u8]) {
        self.data.extend_from_slice(bytes);
    }
    pub fn write_string(&mut self, s: &str) {
        self.write_u32(s.len() as u32);
        self.write_bytes(s.as_bytes());
    }
    pub fn patch_u32(&mut self, offset: usize, v: u32) {
        debug_assert!(offset + 4 <= self.data.len());
        if offset + 4 <= self.data.len() {
            self.data[offset..offset + 4].copy_from_slice(&v.to_le_bytes());
        }
    }
}

pub struct BinaryReader<'a> {
    data: &'a [u8],
    offset: usize,
}
impl<'a> BinaryReader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, offset: 0 }
    }
    pub fn offset(&self) -> usize {
        self.offset
    }
    pub fn remaining(&self) -> usize {
        self.data.len() - self.offset
    }
    pub fn at_end(&self) -> bool {
        self.offset >= self.data.len()
    }
    pub fn read_u8(&mut self) -> Option<u8> {
        let v = *self.data.get(self.offset)?;
        self.offset += 1;
        Some(v)
    }
    pub fn read_u16(&mut self) -> Option<u16> {
        let s = self.data.get(self.offset..self.offset + 2)?;
        self.offset += 2;
        Some(u16::from_le_bytes(s.try_into().ok()?))
    }
    pub fn read_u32(&mut self) -> Option<u32> {
        let s = self.data.get(self.offset..self.offset + 4)?;
        self.offset += 4;
        Some(u32::from_le_bytes(s.try_into().ok()?))
    }
    pub fn read_u64(&mut self) -> Option<u64> {
        let s = self.data.get(self.offset..self.off64())?;
        self.offset += 8;
        Some(u64::from_le_bytes(s.try_into().ok()?))
    }
    fn off64(&self) -> usize {
        self.offset + 8
    }
    pub fn read_i32(&mut self) -> Option<i32> {
        Some(self.read_u32()? as i32)
    }
    pub fn read_f32(&mut self) -> Option<f32> {
        Some(f32::from_bits(self.read_u32()?))
    }
    pub fn read_bytes(&mut self, count: usize) -> Option<&'a [u8]> {
        let s = self.data.get(self.offset..self.offset + count)?;
        self.offset += count;
        Some(s)
    }
    /// C++ `take`: on shortfall consumes everything and returns empty.
    pub fn take(&mut self, count: usize) -> &'a [u8] {
        match self.data.get(self.offset..self.offset + count) {
            Some(s) => {
                self.offset += count;
                s
            }
            None => {
                self.offset = self.data.len();
                &[]
            }
        }
    }
}

pub fn write_numeric_array(
    writer: &mut BinaryWriter,
    count: usize,
    element_at: impl Fn(usize) -> u32,
) {
    for i in 0..count {
        writer.write_u32(element_at(i));
    }
}
pub fn read_numeric_array(
    reader: &mut BinaryReader,
    count: usize,
    mut on_element: impl FnMut(u32) -> bool,
) -> bool {
    if count == 0 {
        return true;
    }
    let bytes = count.checked_mul(4);
    match bytes {
        Some(b) if reader.remaining() >= b => {}
        _ => return false,
    }
    for _ in 0..count {
        match reader.read_u32() {
            Some(v) if on_element(v) => {}
            _ => return false,
        }
    }
    true
}
