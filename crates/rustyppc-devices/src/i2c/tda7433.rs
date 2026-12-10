//! ST `TDA7433` `I2C` basic-function audio processor (`Gossamer` Audio I/O card).
//!
//! Attached on Apple `Cuda`'s `I2C` bus at 7-bit slave address `0x45` (8-bit `0x8A`/`0x8B`).
//! Exposes seven 8-bit registers (`0x00..=0x06`) with optional subaddress auto-increment
//! (`subaddr & 0x10 != 0`):
//! - `0x00`: Input Selector
//! - `0x01`: Master Volume Control (`+32 dB..-79 dB` / mute)
//! - `0x02`: Bass & Treble Tone Control
//! - `0x03..=0x06`: Speaker Attenuators (`LF`, `LR`, `RF`, `RR`)
//!
//! # Unimplemented Hardware Scope
//!
//! - **Analog tone and fader DSP**: Register values are retained and acknowledged for firmware
//!   and OS mixer control, without applying analog EQ or secondary attenuation inside the digital
//!   PCM stream.

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::i2c::I2cDevice;

/// Standard 7-bit `I2C` slave address of the `TDA7433` on Gossamer Audio I/O personality cards
/// (8-bit write address `0x8A`, read address `0x8B`).
pub const TDA7433_ADDR7: u8 = 0x45;

/// Number of internal control registers (`0x00..=0x06`).
pub const TDA7433_REG_COUNT: usize = 7;

const SUBADDR_AUTO_INC: u8 = 0x10;
const SUBADDR_REG_MASK: u8 = 0x0F;

/// ST `TDA7433` `I2C` audio volume/tone/fader controller.
pub struct Tda7433 {
    regs: [u8; TDA7433_REG_COUNT],
    cursor: u8,
    auto_inc: bool,
}

impl Default for Tda7433 {
    fn default() -> Self {
        Self::new()
    }
}

impl Tda7433 {
    pub fn new() -> Self {
        Self {
            regs: [0; TDA7433_REG_COUNT],
            cursor: 0,
            auto_inc: false,
        }
    }

    /// Returns the raw value of register `index` (`0..=6`), or `0` for out-of-range indices.
    pub fn reg(&self, index: usize) -> u8 {
        self.regs.get(index).copied().unwrap_or(0)
    }
}

impl I2cDevice for Tda7433 {
    fn write(&mut self, data: &[u8]) -> bool {
        let Some((&subaddr, payload)) = data.split_first() else {
            return true;
        };
        self.cursor = subaddr & SUBADDR_REG_MASK;
        self.auto_inc = (subaddr & SUBADDR_AUTO_INC) != 0;
        for &byte in payload {
            if let Some(slot) = self.regs.get_mut(self.cursor as usize) {
                *slot = byte;
            }
            if self.auto_inc {
                self.cursor = (self.cursor + 1) & SUBADDR_REG_MASK;
            }
        }
        true
    }

    fn read(&mut self, out: &mut [u8]) -> bool {
        for slot in out {
            *slot = self.regs.get(self.cursor as usize).copied().unwrap_or(0);
            if self.auto_inc {
                self.cursor = (self.cursor + 1) & SUBADDR_REG_MASK;
            }
        }
        true
    }

    fn reset(&mut self) {
        self.regs = [0; TDA7433_REG_COUNT];
        self.cursor = 0;
        self.auto_inc = false;
    }
}

impl Snapshotable for Tda7433 {
    fn snapshot_id(&self) -> &'static str {
        "i2c.tda7433"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_bytes(&self.regs)?;
        writer.write_u8(self.cursor)?;
        writer.write_bool(self.auto_inc)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        let bytes = reader.read_bytes()?;
        if bytes.len() != TDA7433_REG_COUNT {
            return Err(SnapshotError::CorruptData("tda7433 register block length"));
        }
        self.regs.copy_from_slice(&bytes);
        self.cursor = reader.read_u8()?;
        self.auto_inc = reader.read_bool()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tda7433_handles_single_and_auto_increment_writes_and_reads() {
        let mut dev = Tda7433::new();

        // Single register writes (matches firmware startup sequence).
        assert!(dev.write(&[0x00, 0x19]));
        assert!(dev.write(&[0x01, 0x6F]));
        assert!(dev.write(&[0x02, 0xFF]));
        assert_eq!(dev.reg(0), 0x19);
        assert_eq!(dev.reg(1), 0x6F);
        assert_eq!(dev.reg(2), 0xFF);

        // Auto-increment burst starting at register 3 (0x10 | 0x03 = 0x13).
        assert!(dev.write(&[0x13, 0x20, 0x21, 0x22, 0x23]));
        assert_eq!(dev.reg(3), 0x20);
        assert_eq!(dev.reg(4), 0x21);
        assert_eq!(dev.reg(5), 0x22);
        assert_eq!(dev.reg(6), 0x23);

        // Combined auto-increment readback from register 0.
        let mut out = [0u8; 4];
        assert!(dev.combined_read(&[0x10], &mut out));
        assert_eq!(out, [0x19, 0x6F, 0xFF, 0x20]);
    }
}
