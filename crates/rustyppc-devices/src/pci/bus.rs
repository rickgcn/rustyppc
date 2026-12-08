//! Reusable PCI bus fabric routing configuration cycles and active BAR memory/I/O accesses.

use std::collections::BTreeMap;

use rustyppc_core::addr::AddrRange;
use rustyppc_core::bus::{BusFault, BusResult};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;

use crate::pci::{BarKind, PciAddress, PciDevice};

/// PCI bus instance owned by a host bridge (such as Grackle, Bandit, or `UniNorth`).
#[derive(Default)]
pub struct PciBus {
    devices: BTreeMap<PciAddress, Box<dyn PciDevice>>,
}

impl PciBus {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn device_count(&self) -> usize {
        self.devices.len()
    }

    /// Attaches `device` at `addr`, returning `false` without overwriting if the slot is occupied.
    pub fn attach(&mut self, addr: PciAddress, device: Box<dyn PciDevice>) -> bool {
        if self.devices.contains_key(&addr) {
            return false;
        }
        self.devices.insert(addr, device);
        true
    }

    pub fn detach(&mut self, addr: PciAddress) -> Option<Box<dyn PciDevice>> {
        self.devices.remove(&addr)
    }

    pub fn device(&self, addr: PciAddress) -> Option<&dyn PciDevice> {
        self.devices.get(&addr).map(Box::as_ref)
    }

    pub fn device_mut(&mut self, addr: PciAddress) -> Option<&mut (dyn PciDevice + 'static)> {
        self.devices.get_mut(&addr).map(Box::as_mut)
    }

    /// Routes a PCI configuration read; empty slots float high (`0xFF`/`0xFFFF`/`0xFFFF_FFFF`)
    /// per PCI Master Abort semantics so firmware bus enumeration never faults.
    pub fn read_config(&mut self, addr: PciAddress, offset: u8, size: AccessSize) -> u32 {
        match self.devices.get_mut(&addr) {
            Some(dev) => dev.read_config(offset, size),
            None => size.mask() as u32,
        }
    }

    /// Routes a PCI configuration write; writes to empty slots are silently ignored.
    pub fn write_config(&mut self, addr: PciAddress, offset: u8, size: AccessSize, value: u32) {
        if let Some(dev) = self.devices.get_mut(&addr) {
            dev.write_config(offset, size, value);
        }
    }

    /// Routes a PCI Memory-space read to the first matching active Memory BAR or Expansion ROM.
    ///
    /// Returns [`BusFault::Unmapped`] if no device claims `pci_addr` so the host bridge can apply
    /// its own Master Abort policy (bus float all-ones vs `TEA#`).
    pub fn read_memory(&mut self, pci_addr: u32, size: AccessSize) -> BusResult<u64> {
        let access = AddrRange::new(u64::from(pci_addr), size.byte_len() as u64)
            .ok_or(BusFault::Unmapped)?;
        for dev in self.devices.values_mut() {
            for bar_idx in 0..6u8 {
                if let Some((BarKind::Memory32 { .. }, range)) =
                    dev.config().active_bar_range(bar_idx)
                    && range.contains_range(access)
                {
                    let offset = u64::from(pci_addr) - range.start();
                    return dev.read_bar(bar_idx, offset, size);
                }
            }
            if let Some(rom_range) = dev.config().active_rom_range()
                && rom_range.contains_range(access)
            {
                let offset = u64::from(pci_addr) - rom_range.start();
                return dev.read_rom(offset, size);
            }
        }
        Err(BusFault::Unmapped)
    }

    /// Routes a PCI Memory-space write to the first matching active Memory BAR.
    pub fn write_memory(&mut self, pci_addr: u32, size: AccessSize, value: u64) -> BusResult<()> {
        let access = AddrRange::new(u64::from(pci_addr), size.byte_len() as u64)
            .ok_or(BusFault::Unmapped)?;
        for dev in self.devices.values_mut() {
            for bar_idx in 0..6u8 {
                if let Some((BarKind::Memory32 { .. }, range)) =
                    dev.config().active_bar_range(bar_idx)
                    && range.contains_range(access)
                {
                    let offset = u64::from(pci_addr) - range.start();
                    return dev.write_bar(bar_idx, offset, size, value);
                }
            }
        }
        Err(BusFault::Unmapped)
    }

    /// Routes a PCI I/O-space read to the first matching active I/O BAR.
    pub fn read_io(&mut self, pci_io_addr: u32, size: AccessSize) -> BusResult<u64> {
        let access = AddrRange::new(u64::from(pci_io_addr), size.byte_len() as u64)
            .ok_or(BusFault::Unmapped)?;
        for dev in self.devices.values_mut() {
            for bar_idx in 0..6u8 {
                if let Some((BarKind::Io, range)) = dev.config().active_bar_range(bar_idx)
                    && range.contains_range(access)
                {
                    let offset = u64::from(pci_io_addr) - range.start();
                    return dev.read_bar(bar_idx, offset, size);
                }
            }
        }
        Err(BusFault::Unmapped)
    }

    /// Routes a PCI I/O-space write to the first matching active I/O BAR.
    pub fn write_io(&mut self, pci_io_addr: u32, size: AccessSize, value: u64) -> BusResult<()> {
        let access = AddrRange::new(u64::from(pci_io_addr), size.byte_len() as u64)
            .ok_or(BusFault::Unmapped)?;
        for dev in self.devices.values_mut() {
            for bar_idx in 0..6u8 {
                if let Some((BarKind::Io, range)) = dev.config().active_bar_range(bar_idx)
                    && range.contains_range(access)
                {
                    let offset = u64::from(pci_io_addr) - range.start();
                    return dev.write_bar(bar_idx, offset, size, value);
                }
            }
        }
        Err(BusFault::Unmapped)
    }

    pub fn reset(&mut self, hard: bool) {
        for dev in self.devices.values_mut() {
            dev.reset(hard);
        }
    }

    /// Advances all attached PCI devices up to virtual timestamp `now`.
    pub fn tick(&mut self, now: VirtTime) {
        for dev in self.devices.values_mut() {
            dev.tick(now);
        }
    }

    /// Returns the earliest scheduled event deadline across all attached PCI devices.
    pub fn next_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        self.devices
            .values()
            .filter_map(|dev| dev.next_deadline(now))
            .min()
    }
}

impl Snapshotable for PciBus {
    fn snapshot_id(&self) -> &'static str {
        "pci.bus"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.devices.len() as u32)?;
        for (&addr, dev) in &self.devices {
            writer.write_u8(addr.bus)?;
            writer.write_u8(addr.device)?;
            writer.write_u8(addr.function)?;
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
            return Err(SnapshotError::CorruptData("pci device count mismatch"));
        }
        for (&addr, dev) in &mut self.devices {
            let bus = reader.read_u8()?;
            let device = reader.read_u8()?;
            let func = reader.read_u8()?;
            if (bus, device, func) != (addr.bus, addr.device, addr.function) {
                return Err(SnapshotError::CorruptData("pci device address mismatch"));
            }
            let id_bytes = reader.read_bytes()?;
            if id_bytes != dev.snapshot_id().as_bytes() {
                return Err(SnapshotError::CorruptData(
                    "pci device snapshot_id mismatch",
                ));
            }
            let dev_ver = reader.read_u32()?;
            dev.load_state(dev_ver, reader)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pci::{BarSpec, CMD_IO_ENABLE, CMD_MEM_ENABLE, PciConfigSpace, PciHeaderInit};

    struct MockPciDev {
        cfg: PciConfigSpace,
        mem_reg: u32,
        io_reg: u32,
        rom: [u8; 4],
    }

    impl MockPciDev {
        fn new() -> Self {
            let header = PciHeaderInit {
                vendor_id: 0x1002,
                device_id: 0x4750,
                revision_id: 0x5C,
                prog_if: 0,
                subclass: 0,
                class_code: 3,
                header_type: 0,
                subsystem_vendor_id: 0,
                subsystem_id: 0,
                interrupt_pin: 1,
            };
            let bars = [
                BarSpec {
                    index: 0,
                    kind: BarKind::Memory32 { prefetchable: true },
                    size: 0x1000,
                },
                BarSpec {
                    index: 1,
                    kind: BarKind::Io,
                    size: 0x100,
                },
            ];
            Self {
                cfg: PciConfigSpace::new(header, &bars, Some(0x1000)),
                mem_reg: 0,
                io_reg: 0,
                rom: [0x55, 0xAA, 0x12, 0x34],
            }
        }
    }

    impl Snapshotable for MockPciDev {
        fn snapshot_id(&self) -> &'static str {
            "test.mock_pci"
        }
        fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
            self.cfg.save_state(writer)?;
            writer.write_u32(self.mem_reg)?;
            writer.write_u32(self.io_reg)
        }
        fn load_state(
            &mut self,
            version: u32,
            reader: &mut dyn SnapshotReader,
        ) -> SnapshotResult<()> {
            self.cfg.load_state(version, reader)?;
            self.mem_reg = reader.read_u32()?;
            self.io_reg = reader.read_u32()?;
            Ok(())
        }
    }

    impl PciDevice for MockPciDev {
        fn config(&self) -> &PciConfigSpace {
            &self.cfg
        }
        fn config_mut(&mut self) -> &mut PciConfigSpace {
            &mut self.cfg
        }
        fn read_bar(&mut self, bar_index: u8, offset: u64, size: AccessSize) -> BusResult<u64> {
            match (bar_index, offset, size) {
                (0, 0, AccessSize::U32) => Ok(u64::from(self.mem_reg)),
                (1, 0, AccessSize::U32) => Ok(u64::from(self.io_reg)),
                _ => Err(BusFault::Unmapped),
            }
        }
        fn write_bar(
            &mut self,
            bar_index: u8,
            offset: u64,
            size: AccessSize,
            value: u64,
        ) -> BusResult<()> {
            match (bar_index, offset, size) {
                (0, 0, AccessSize::U32) => {
                    self.mem_reg = value as u32;
                    Ok(())
                }
                (1, 0, AccessSize::U32) => {
                    self.io_reg = value as u32;
                    Ok(())
                }
                _ => Err(BusFault::Unmapped),
            }
        }
        fn read_rom(&mut self, offset: u64, size: AccessSize) -> BusResult<u64> {
            if offset == 0 && size == AccessSize::U32 {
                Ok(u64::from(u32::from_le_bytes(self.rom)))
            } else {
                Err(BusFault::Unmapped)
            }
        }
    }

    #[test]
    fn pci_bus_enumerates_master_abort_and_routes_bars_and_expansion_rom() {
        let mut bus = PciBus::new();
        let slot = PciAddress::new(0, 18, 0).unwrap();
        let empty = PciAddress::new(0, 19, 0).unwrap();

        assert!(bus.attach(slot, Box::new(MockPciDev::new())));
        assert!(!bus.attach(slot, Box::new(MockPciDev::new())));

        // Config read hits installed device; empty slot returns PCI Master Abort all-ones.
        assert_eq!(bus.read_config(slot, 0x00, AccessSize::U32), 0x4750_1002);
        assert_eq!(bus.read_config(empty, 0x00, AccessSize::U32), 0xFFFF_FFFF);
        assert_eq!(bus.read_config(empty, 0x00, AccessSize::U8), 0xFF);

        // Before BAR assignment, memory and I/O accesses return Unmapped.
        assert_eq!(
            bus.read_memory(0x8100_0000, AccessSize::U32),
            Err(BusFault::Unmapped)
        );

        // Program BAR0 (mem), BAR1 (I/O), Expansion ROM BAR, and enable MEM + IO decode.
        bus.write_config(slot, 0x10, AccessSize::U32, 0x8100_0000);
        bus.write_config(slot, 0x14, AccessSize::U32, 0x0000_0800);
        bus.write_config(slot, 0x30, AccessSize::U32, 0x8200_0001);
        bus.write_config(
            slot,
            0x04,
            AccessSize::U16,
            u32::from(CMD_MEM_ENABLE | CMD_IO_ENABLE),
        );

        bus.write_memory(0x8100_0000, AccessSize::U32, 0xCAFE_BABE)
            .unwrap();
        assert_eq!(
            bus.read_memory(0x8100_0000, AccessSize::U32).unwrap(),
            0xCAFE_BABE
        );

        bus.write_io(0x0000_0800, AccessSize::U32, 0x1234_5678)
            .unwrap();
        assert_eq!(
            bus.read_io(0x0000_0800, AccessSize::U32).unwrap(),
            0x1234_5678
        );

        assert_eq!(
            bus.read_memory(0x8200_0000, AccessSize::U32).unwrap(),
            0x3412_AA55
        );

        // Reset disables BAR decoding again.
        bus.reset(true);
        assert_eq!(
            bus.read_memory(0x8100_0000, AccessSize::U32),
            Err(BusFault::Unmapped)
        );
    }
}
