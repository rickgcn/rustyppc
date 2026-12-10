//! Apple `PERCH` personality-card identification `EEPROM` (`I2C` 7-bit address `0x53`).
//!
//! Models the 256-byte read-only `I2C` presence/identification `EEPROM` mounted on Gossamer
//! personality cards (such as the `Whisper` Audio I/O card) on Apple `Cuda`'s `I2C` bus at 7-bit
//! address `0x53` (8-bit write `0xA6`, read `0xA7`).
//!
//! Open Firmware reads the leading descriptor record starting with big-endian magic `0x0FAA55AA`
//! followed by NUL-terminated ASCII device strings and 32-bit big-endian version/flags words to
//! populate the `/perch` device-tree node.
//!
//! # Unimplemented Hardware Scope
//!
//! - **In-circuit `EEPROM` programming**: Host writes update only the internal byte cursor; the
//!   identification contents are write-protected.

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::i2c::I2cDevice;

/// Standard 7-bit `I2C` slave address of the Gossamer `PERCH` personality-card `EEPROM`
/// (8-bit write `0xA6`, read `0xA7`).
pub const PERCH_EEPROM_ADDR7: u8 = 0x53;

/// Total addressable size of the `PERCH` `I2C` `EEPROM` in bytes (`AT24C02`).
pub const PERCH_EEPROM_SIZE: usize = 256;

/// Big-endian magic word (`0x0FAA55AA`) validated by Open Firmware at byte offset `0`.
pub const PERCH_MAGIC: u32 = 0x0FAA_55AA;

/// Structured fields encoded into a Gossamer `PERCH` personality-card `EEPROM`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PerchDescriptor<'a> {
    pub card_compatible: &'a str,
    pub version: u32,
    pub audio_compatible: &'a str,
    pub audio_flags: u32,
    pub video_in_compatible: &'a str,
    pub video_in_flags: u32,
    pub front_panel_compatible: &'a str,
    pub front_panel_flags: u32,
}

/// Read-only `I2C` `PERCH` personality-card identification `EEPROM`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PerchEeprom {
    data: [u8; PERCH_EEPROM_SIZE],
    cursor: u8,
}

impl PerchEeprom {
    /// Creates an `EEPROM` initialized with raw 256-byte contents.
    pub fn from_bytes(data: [u8; PERCH_EEPROM_SIZE]) -> Self {
        Self { data, cursor: 0 }
    }

    /// Encodes a structured [`PerchDescriptor`] into a 256-byte `PERCH` `EEPROM` image.
    ///
    /// Returns `None` if the encoded descriptor exceeds [`PERCH_EEPROM_SIZE`].
    pub fn from_descriptor(desc: PerchDescriptor<'_>) -> Option<Self> {
        let mut data = [0u8; PERCH_EEPROM_SIZE];
        let mut pos = 0usize;

        let mut push_bytes = |src: &[u8]| -> Option<()> {
            let end = pos.checked_add(src.len())?;
            if end > PERCH_EEPROM_SIZE {
                return None;
            }
            data[pos..end].copy_from_slice(src);
            pos = end;
            Some(())
        };

        push_bytes(&PERCH_MAGIC.to_be_bytes())?;
        for (text, word) in [
            (desc.card_compatible, desc.version),
            (desc.audio_compatible, desc.audio_flags),
            (desc.video_in_compatible, desc.video_in_flags),
            (desc.front_panel_compatible, desc.front_panel_flags),
        ] {
            push_bytes(text.as_bytes())?;
            push_bytes(&[0])?;
            push_bytes(&word.to_be_bytes())?;
        }

        Some(Self::from_bytes(data))
    }

    /// Returns the `PERCH` identification `EEPROM` image for Apple's Gossamer Audio I/O
    /// (`Whisper`) personality card (`compatible = "whisper"`, audio `"awacs"`, no video-in).
    pub fn whisper_audio() -> Self {
        Self::from_descriptor(PerchDescriptor {
            card_compatible: "whisper",
            version: 0,
            audio_compatible: "awacs",
            audio_flags: 0,
            video_in_compatible: "",
            video_in_flags: 0,
            front_panel_compatible: "",
            front_panel_flags: 0,
        })
        .expect("Whisper PERCH descriptor fits in 256-byte EEPROM")
    }

    pub fn data(&self) -> &[u8; PERCH_EEPROM_SIZE] {
        &self.data
    }

    pub fn read_at(&self, offset: u8) -> u8 {
        self.data[usize::from(offset)]
    }
}

impl I2cDevice for PerchEeprom {
    fn write(&mut self, data: &[u8]) -> bool {
        if let Some(&subaddr) = data.first() {
            self.cursor = subaddr;
        }
        true
    }

    fn read(&mut self, out: &mut [u8]) -> bool {
        for slot in out.iter_mut() {
            *slot = self.data[usize::from(self.cursor)];
            self.cursor = self.cursor.wrapping_add(1);
        }
        true
    }

    fn reset(&mut self) {
        self.cursor = 0;
    }
}

impl Snapshotable for PerchEeprom {
    fn snapshot_id(&self) -> &'static str {
        "i2c.perch_eeprom"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.cursor)?;
        writer.write_bytes(&self.data)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.cursor = reader.read_u8()?;
        let bytes = reader.read_bytes()?;
        if bytes.len() != PERCH_EEPROM_SIZE {
            return Err(SnapshotError::CorruptData("perch eeprom must be 256 bytes"));
        }
        self.data.copy_from_slice(&bytes);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whisper_perch_eeprom_encodes_expected_header_and_supports_sequential_reads() {
        let mut eeprom = PerchEeprom::whisper_audio();
        let mut header = [0u8; 38];
        assert!(eeprom.combined_read(&[0x00], &mut header));

        assert_eq!(&header[0..4], &[0x0F, 0xAA, 0x55, 0xAA]);
        assert_eq!(&header[4..12], b"whisper\0");
        assert_eq!(&header[12..16], &[0, 0, 0, 0]);
        assert_eq!(&header[16..22], b"awacs\0");
        assert_eq!(&header[22..38], &[0u8; 16]);

        // Sequential wrap across byte 255 -> 0 returns the magic lead byte.
        let mut wrap = [0u8; 2];
        assert!(eeprom.combined_read(&[0xFF], &mut wrap));
        assert_eq!(wrap, [0x00, 0x0F]);
    }
}
