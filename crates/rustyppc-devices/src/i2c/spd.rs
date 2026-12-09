//! `JEDEC` Standard 21-C 168-pin `SDRAM` Serial Presence Detect (`SPD`) `EEPROM` model.
//!
//! Emulates an `AT24C02`-compatible 128-byte read-only `I2C` presence-detect `EEPROM` and
//! synthesizes compliant `PC100` 3.3V unbuffered `x64` `SDRAM` `SPD` tables (`JEDEC 21-C
//! §4.1.2.5 / §4.5.4`, `G3DEVNOTE §4 Table 4-1 & 4-2`, `MPC106UM §6.4`).
//!
//! # Unimplemented Hardware Scope
//!
//! - **`EEPROM` write programming**: Host writes update only the internal read pointer (`cursor`);
//!   in-circuit `SPD` programming is write-protected as on standard memory modules.

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::i2c::I2cDevice;

/// Standard `JEDEC` `SDRAM` `SPD` payload size in bytes.
pub const SPD_SIZE: usize = 128;

/// Read-only `I2C` `SDRAM` Serial Presence Detect (`SPD`) `EEPROM`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SdramSpdEeprom {
    data: [u8; SPD_SIZE],
    cursor: u8,
}

impl SdramSpdEeprom {
    /// Creates an `SPD` `EEPROM` initialized with raw 128-byte contents.
    pub fn from_bytes(data: [u8; SPD_SIZE]) -> Self {
        Self { data, cursor: 0 }
    }

    /// Synthesizes a `JEDEC` 21-C `PC100` 3.3V unbuffered `x64` `SDRAM` `SPD` image for
    /// `size_mib` (`8`, `16`, `32`, `64`, `128`, or `256` MiB).
    ///
    /// Geometry parameters satisfy both `2^rows * 2^cols * device_banks * 8 * module_ranks == size`
    /// and `MPC106` Rev 4.0 address-multiplexing constraints (`G3DEVNOTE §4 Table 4-1 & 4-2`,
    /// `MPC106UM §6.4`: at most 12 row bits when 4 internal device banks use `SDBA1`/`SDMA0`).
    pub fn for_pc100_dimm(size_mib: u32) -> Option<Self> {
        // (rows, cols, module_ranks, device_banks, device_width_bits, bank_density_code)
        let (rows, cols, ranks, dev_banks, dev_width, density) = match size_mib {
            8 => (11u8, 8u8, 1u8, 2u8, 16u8, 0x02u8),
            16 => (11, 9, 1, 2, 8, 0x04),
            32 => (11, 9, 2, 2, 8, 0x04),
            64 => (12, 9, 1, 4, 8, 0x10),
            128 => (12, 9, 2, 4, 8, 0x10),
            256 => (12, 10, 2, 4, 8, 0x20),
            _ => return None,
        };

        let mut spd = [0u8; SPD_SIZE];
        spd[0] = 0x80; // 128 bytes written
        spd[1] = 0x08; // 256-byte total EEPROM size (2^8)
        spd[2] = 0x04; // Memory type: SDRAM
        spd[3] = rows; // Row address bits (symmetric banks)
        spd[4] = cols; // Column address bits (symmetric banks)
        spd[5] = ranks; // Number of physical DIMM ranks (module banks)
        spd[6] = 0x40; // Module data width LSB: 64 bits (x64)
        spd[7] = 0x00; // Module data width MSB
        spd[8] = 0x01; // Voltage interface: LVTTL (3.3V)
        spd[9] = 0xA0; // tCK at highest CAS latency (CL3): 10.0 ns (100 MHz)
        spd[10] = 0x60; // tAC at highest CAS latency (CL3): 6.0 ns (<= 7 ns)
        spd[11] = 0x00; // DIMM configuration type: non-parity / non-ECC
        spd[12] = 0x80; // Refresh rate: normal 15.625 us + self-refresh supported
        spd[13] = dev_width; // Primary SDRAM device width (x8 or x16)
        spd[14] = 0x00; // Error-checking SDRAM width: none
        spd[15] = 0x01; // Minimum clock delay back-to-back random column (tCCD = 1 clock)
        spd[16] = 0x8F; // Burst lengths supported: 1, 2, 4, 8, and full page
        spd[17] = dev_banks; // Internal banks per SDRAM device (2 or 4)
        spd[18] = 0x06; // Supported CAS latencies: CL2 (bit 1) and CL3 (bit 2)
        spd[19] = 0x01; // CS latency: 0 clocks
        spd[20] = 0x01; // WE latency: 0 clocks
        spd[21] = 0x00; // Module attributes: unbuffered, non-registered
        spd[22] = 0x0E; // Device attributes: early RAS precharge, auto-precharge, precharge-all
        spd[23] = 0xA0; // tCK at CL_max - 1 (CL2): 10.0 ns
        spd[24] = 0x60; // tAC at CL_max - 1 (CL2): 6.0 ns
        spd[27] = 0x14; // tRP: 20 ns
        spd[28] = 0x14; // tRRD: 20 ns
        spd[29] = 0x14; // tRCD: 20 ns
        spd[30] = 0x2D; // tRAS: 45 ns
        spd[31] = density; // Module bank density bitmap
        spd[32] = 0x20; // Address/command setup time (tIS): 2.0 ns
        spd[33] = 0x10; // Address/command hold time (tIH): 1.0 ns
        spd[34] = 0x20; // Data/mask setup time (tDS): 2.0 ns
        spd[35] = 0x10; // Data/mask hold time (tDH): 1.0 ns
        spd[62] = 0x12; // SPD revision 1.2 (PC100)
        spd[63] = spd[..63].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        spd[126] = 0x64; // Intel PC100 frequency specification: 100 MHz
        spd[127] = 0x8F; // Intel PC100 module details: CL2/CL3, 66/100 MHz

        Some(Self::from_bytes(spd))
    }

    pub fn data(&self) -> &[u8; SPD_SIZE] {
        &self.data
    }

    pub fn read_at(&self, offset: u8) -> u8 {
        self.data[(offset as usize) % SPD_SIZE]
    }
}

impl I2cDevice for SdramSpdEeprom {
    fn write(&mut self, data: &[u8]) -> bool {
        if let Some(&subaddr) = data.first() {
            self.cursor = subaddr & 0x7F;
        }
        true
    }

    fn read(&mut self, out: &mut [u8]) -> bool {
        for slot in out.iter_mut() {
            *slot = self.data[(self.cursor as usize) % SPD_SIZE];
            self.cursor = self.cursor.wrapping_add(1) & 0x7F;
        }
        true
    }

    fn reset(&mut self) {
        self.cursor = 0;
    }
}

impl Snapshotable for SdramSpdEeprom {
    fn snapshot_id(&self) -> &'static str {
        "i2c.sdram_spd"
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
        self.cursor = reader.read_u8()? & 0x7F;
        let bytes = reader.read_bytes()?;
        if bytes.len() != SPD_SIZE {
            return Err(SnapshotError::CorruptData("sdram spd must be 128 bytes"));
        }
        self.data.copy_from_slice(&bytes);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pc100_spd_geometry_and_checksum_match_all_supported_sizes() {
        for &size_mib in &[8u32, 16, 32, 64, 128, 256] {
            let eeprom = SdramSpdEeprom::for_pc100_dimm(size_mib).expect("supported DIMM size");
            let d = eeprom.data();

            assert_eq!(d[0], 0x80);
            assert_eq!(d[2], 0x04); // SDRAM
            assert_eq!(u16::from_le_bytes([d[6], d[7]]), 64);

            // Verify geometry formula: 2^rows * 2^cols * dev_banks * 8B * ranks == size_mib * 1 MiB.
            let rows = u64::from(d[3]);
            let cols = u64::from(d[4]);
            let ranks = u64::from(d[5]);
            let dev_banks = u64::from(d[17]);
            let rank_bytes = (1u64 << rows) * (1u64 << cols) * dev_banks * 8;
            assert_eq!(rank_bytes * ranks, u64::from(size_mib) * 1024 * 1024);

            // Verify JEDEC Byte 31 density encoding matches rank size (bit 0 = 4 MiB).
            let rank_mib = rank_bytes / (1024 * 1024);
            assert_eq!(u64::from(d[31]) * 4, rank_mib);

            // Verify Byte 63 arithmetic checksum over bytes 0..=62.
            let expected_sum = d[..63].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
            assert_eq!(d[63], expected_sum);
        }

        assert!(SdramSpdEeprom::for_pc100_dimm(0).is_none());
        assert!(SdramSpdEeprom::for_pc100_dimm(512).is_none());
    }

    #[test]
    fn sequential_read_wraps_and_combined_read_positions_cursor() {
        let mut eeprom = SdramSpdEeprom::for_pc100_dimm(64).unwrap();
        let mut buf = [0u8; 3];
        assert!(eeprom.combined_read(&[3], &mut buf));
        assert_eq!(buf, [12, 9, 1]); // rows=12, cols=9, ranks=1

        // Cursor now sits at 6 (data width LSB/MSB = 0x40, 0x00).
        let mut width = [0u8; 2];
        assert!(eeprom.read(&mut width));
        assert_eq!(width, [0x40, 0x00]);

        // Wrap around byte 127 -> 0.
        let mut wrap = [0u8; 2];
        assert!(eeprom.combined_read(&[127], &mut wrap));
        assert_eq!(wrap, [0x8F, 0x80]);

        eeprom.reset();
        let mut first = [0u8; 1];
        assert!(eeprom.read(&mut first));
        assert_eq!(first[0], 0x80);
    }
}
