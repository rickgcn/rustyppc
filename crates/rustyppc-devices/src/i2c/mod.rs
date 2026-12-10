//! Generic `I2C` (`IIC`) transaction bus and peripheral device contract.
//!
//! Models packet-oriented `I2C` host transfers (such as Apple `Cuda`, `PMU`, and `DDC2B` display
//! links) over 7-bit slave addresses (`0x00..=0x7F`) without bit-banging individual `SDA`/`SCL`
//! wire edges.
//!
//! # Unimplemented Hardware Scope
//!
//! - **10-bit `I2C` addressing and multi-master arbitration**: Only standard 7-bit slave addresses
//!   and single-master synchronous transactions are modeled.
//! - **Clock stretching and bus timing faults**: Slaves respond deterministically within a single
//!   host transaction without simulating `SCL` hold delays.

pub mod perch;
pub mod spd;
pub mod tda7433;

use std::collections::BTreeMap;

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

/// Maximum valid 7-bit `I2C` slave address.
pub const MAX_ADDR_7BIT: u8 = 0x7F;

/// Peripheral attached to an [`I2cBus`] at a 7-bit slave address.
pub trait I2cDevice: Send + Snapshotable {
    /// Handles a host write transaction (`START -> addr+W -> data... -> STOP`).
    ///
    /// Returning `false` signals a `NACK` to the bus master.
    fn write(&mut self, data: &[u8]) -> bool;

    /// Handles a host read transaction (`START -> addr+R -> out... -> STOP`).
    ///
    /// Returning `false` signals a `NACK` to the bus master.
    fn read(&mut self, out: &mut [u8]) -> bool;

    /// Handles a combined write-then-read transaction (`START -> addr+W -> subaddr -> Sr -> addr+R -> out -> STOP`).
    fn combined_read(&mut self, subaddr: &[u8], out: &mut [u8]) -> bool {
        self.write(subaddr) && self.read(out)
    }

    /// Resets transient device protocol state (such as internal register cursors).
    fn reset(&mut self) {}
}

/// Collection of [`I2cDevice`] slaves addressed by 7-bit `I2C` address (`0x00..=0x7F`).
#[derive(Default)]
pub struct I2cBus {
    devices: BTreeMap<u8, Box<dyn I2cDevice>>,
}

impl I2cBus {
    pub fn new() -> Self {
        Self::default()
    }

    /// Attaches `device` at 7-bit address `addr7`, returning `false` if `addr7 > 0x7F` or already occupied.
    pub fn attach(&mut self, addr7: u8, device: Box<dyn I2cDevice>) -> bool {
        if addr7 > MAX_ADDR_7BIT || self.devices.contains_key(&addr7) {
            return false;
        }
        self.devices.insert(addr7, device);
        true
    }

    pub fn len(&self) -> usize {
        self.devices.len()
    }

    pub fn is_empty(&self) -> bool {
        self.devices.is_empty()
    }

    pub fn contains(&self, addr7: u8) -> bool {
        self.devices.contains_key(&addr7)
    }

    /// Dispatches a write transaction to 7-bit slave `addr7`; returns `false` (`NACK`) if absent.
    pub fn write(&mut self, addr7: u8, data: &[u8]) -> bool {
        match self.devices.get_mut(&addr7) {
            Some(dev) => dev.write(data),
            None => false,
        }
    }

    /// Dispatches a read transaction to 7-bit slave `addr7`; returns `false` (`NACK`) if absent.
    pub fn read(&mut self, addr7: u8, out: &mut [u8]) -> bool {
        match self.devices.get_mut(&addr7) {
            Some(dev) => dev.read(out),
            None => false,
        }
    }

    /// Dispatches a combined-format write-then-read transaction to `addr7`; returns `false` if absent.
    pub fn combined_read(&mut self, addr7: u8, subaddr: &[u8], out: &mut [u8]) -> bool {
        match self.devices.get_mut(&addr7) {
            Some(dev) => dev.combined_read(subaddr, out),
            None => false,
        }
    }

    /// Resets all attached `I2C` slaves in deterministic address order.
    pub fn reset(&mut self) {
        for dev in self.devices.values_mut() {
            dev.reset();
        }
    }
}

impl Snapshotable for I2cBus {
    fn snapshot_id(&self) -> &'static str {
        "i2c.bus"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.devices.len() as u32)?;
        for (&addr7, dev) in &self.devices {
            writer.write_u8(addr7)?;
            writer.write_bytes(dev.snapshot_id().as_bytes())?;
            writer.write_u32(dev.snapshot_version())?;
            dev.save_state(writer)?;
        }
        Ok(())
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        let count = reader.read_u32()? as usize;
        if count != self.devices.len() {
            return Err(SnapshotError::CorruptData("i2c bus device count mismatch"));
        }
        for _ in 0..count {
            let addr7 = reader.read_u8()?;
            let id = reader.read_bytes()?;
            let dev_version = reader.read_u32()?;
            let dev = self
                .devices
                .get_mut(&addr7)
                .ok_or(SnapshotError::CorruptData("i2c device missing at address"))?;
            if dev.snapshot_id().as_bytes() != id.as_slice() {
                return Err(SnapshotError::CorruptData(
                    "i2c device snapshot_id mismatch",
                ));
            }
            dev.load_state(dev_version, reader)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::i2c::spd::SdramSpdEeprom;

    #[test]
    fn bus_validates_addresses_routes_transactions_and_nacks_empty_slots() {
        let mut bus = I2cBus::new();
        let spd = SdramSpdEeprom::for_pc100_dimm(128).expect("128 MiB SPD");
        assert!(!bus.attach(0x80, Box::new(SdramSpdEeprom::for_pc100_dimm(16).unwrap())));
        assert!(bus.attach(0x50, Box::new(spd)));
        assert!(!bus.attach(0x50, Box::new(SdramSpdEeprom::for_pc100_dimm(16).unwrap())));
        assert_eq!(bus.len(), 1);

        let mut byte = [0u8; 1];
        assert!(bus.combined_read(0x50, &[2], &mut byte));
        assert_eq!(byte[0], 0x04); // SDRAM memory type

        // Empty slot 1 (0x51) must NACK.
        assert!(!bus.combined_read(0x51, &[2], &mut byte));
        assert!(!bus.write(0x51, &[0]));
        assert!(!bus.read(0x51, &mut byte));
    }
}
