//! Apple Heathrow 8 KiB Nonvolatile RAM (`G3DEVNOTE §2`).
//!
//! Mapped across Heathrow BAR0 offsets `0x60000..0x80000` (128 KiB window) with a
//! 16-byte stride between adjacent NVRAM bytes (`index = (offset >> 4) & 0x1FFF`).

use rustyppc_core::bus::BusResult;
use rustyppc_core::endian::AccessSize;
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

/// Logical capacity of Heathrow NVRAM in bytes (8 KiB).
pub const NVRAM_SIZE: usize = 8192;

/// Heathrow BAR0 window size occupied by strided NVRAM (`8192 * 16 = 128 KiB`).
pub const NVRAM_WINDOW_SIZE: u64 = 0x2_0000;

/// 8 KiB battery-backed NVRAM holding Open Firmware variables and classic Mac OS PRAM.
#[derive(Debug, Clone)]
pub struct HeathrowNvram {
    bytes: Box<[u8; NVRAM_SIZE]>,
    dirty: bool,
}

impl Default for HeathrowNvram {
    fn default() -> Self {
        Self::new()
    }
}

impl HeathrowNvram {
    pub fn new() -> Self {
        Self {
            bytes: Box::new([0; NVRAM_SIZE]),
            dirty: false,
        }
    }

    pub fn from_bytes(initial: &[u8]) -> Self {
        let mut nvram = Self::new();
        nvram.load_bytes(initial);
        nvram.dirty = false;
        nvram
    }

    pub fn data(&self) -> &[u8; NVRAM_SIZE] {
        &self.bytes
    }

    pub fn load_bytes(&mut self, src: &[u8]) {
        let len = src.len().min(NVRAM_SIZE);
        self.bytes[..len].copy_from_slice(&src[..len]);
        if len < NVRAM_SIZE {
            self.bytes[len..].fill(0);
        }
        self.dirty = true;
    }

    pub fn is_dirty(&self) -> bool {
        self.dirty
    }

    pub fn clear_dirty(&mut self) {
        self.dirty = false;
    }

    pub fn read_byte(&self, index: usize) -> u8 {
        self.bytes[index & (NVRAM_SIZE - 1)]
    }

    pub fn write_byte(&mut self, index: usize, value: u8) {
        let slot = &mut self.bytes[index & (NVRAM_SIZE - 1)];
        if *slot != value {
            *slot = value;
            self.dirty = true;
        }
    }

    /// Reads NVRAM at relative offset `0..NVRAM_WINDOW_SIZE` using Heathrow's 16-byte stride.
    pub fn read_mmio(&self, offset: u64, size: AccessSize) -> BusResult<u64> {
        let idx = ((offset as usize) >> 4) & (NVRAM_SIZE - 1);
        let b = self.bytes[idx];
        match size {
            AccessSize::U8 => Ok(u64::from(b)),
            AccessSize::U16 | AccessSize::U32 | AccessSize::U64 => Ok(u64::from(b)),
        }
    }

    /// Writes NVRAM at relative offset `0..NVRAM_WINDOW_SIZE` using Heathrow's 16-byte stride.
    pub fn write_mmio(&mut self, offset: u64, _size: AccessSize, value: u64) -> BusResult<()> {
        let idx = ((offset as usize) >> 4) & (NVRAM_SIZE - 1);
        self.write_byte(idx, value as u8);
        Ok(())
    }
}

impl Snapshotable for HeathrowNvram {
    fn snapshot_id(&self) -> &'static str {
        "macio.heathrow.nvram"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_bytes(self.bytes.as_slice())
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        let raw = reader.read_bytes()?;
        if raw.len() != NVRAM_SIZE {
            return Err(SnapshotError::CorruptData(
                "heathrow nvram must be 8192 bytes",
            ));
        }
        self.bytes.copy_from_slice(&raw);
        self.dirty = true;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strided_mmio_maps_128k_window_to_8k_storage() {
        let mut nvram = HeathrowNvram::new();
        assert!(!nvram.is_dirty());

        // Byte index 0x1300 lives at MMIO offset 0x1300 << 4 = 0x13000.
        nvram.write_mmio(0x13000, AccessSize::U8, 0x5A).unwrap();
        assert!(nvram.is_dirty());
        assert_eq!(nvram.read_byte(0x1300), 0x5A);
        assert_eq!(nvram.read_mmio(0x13000, AccessSize::U8).unwrap(), 0x5A);
        assert_eq!(nvram.read_byte(0x1301), 0x00);

        nvram.clear_dirty();
        assert!(!nvram.is_dirty());
    }
}
