//! Generic PCI Local Bus 2.1 configuration space, BAR sizing, and device contract (`APCI`, `IEEE1275-PCI`).

pub mod bus;

use std::fmt;

use rustyppc_core::addr::AddrRange;
use rustyppc_core::bus::BusResult;
use rustyppc_core::endian::AccessSize;
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;

/// PCI Command register bit 0: I/O Space decode enable.
pub const CMD_IO_ENABLE: u16 = 1 << 0;
/// PCI Command register bit 1: Memory Space decode enable.
pub const CMD_MEM_ENABLE: u16 = 1 << 1;
/// PCI Command register bit 2: Bus Master enable.
pub const CMD_BUS_MASTER: u16 = 1 << 2;

/// PCI Status register upper byte W1C mask (bits `15:8` are write-1-to-clear).
const STATUS_W1C_MASK: u16 = 0xF900;

/// Geographic PCI `(bus, device, function)` slot address.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PciAddress {
    pub bus: u8,
    pub device: u8,
    pub function: u8,
}

impl PciAddress {
    /// Creates a validated PCI address (`device < 32`, `function < 8`).
    pub const fn new(bus: u8, device: u8, function: u8) -> Option<Self> {
        if device < 32 && function < 8 {
            Some(Self {
                bus,
                device,
                function,
            })
        } else {
            None
        }
    }

    /// Encodes a Mechanism #1 `CONFIG_ADDR` word with bit 31 (Enable) set.
    pub const fn encode_config_addr(self, reg_offset: u8) -> u32 {
        0x8000_0000
            | ((self.bus as u32) << 16)
            | ((self.device as u32) << 11)
            | ((self.function as u32) << 8)
            | ((reg_offset as u32) & 0xFC)
    }

    /// Decodes a Mechanism #1 `CONFIG_ADDR` word, returning `None` if bit 31 (Enable) is clear.
    pub const fn from_config_addr(raw: u32) -> Option<(Self, u8)> {
        if (raw & 0x8000_0000) == 0 {
            return None;
        }
        let bus = ((raw >> 16) & 0xFF) as u8;
        let device = ((raw >> 11) & 0x1F) as u8;
        let function = ((raw >> 8) & 0x07) as u8;
        let reg = (raw & 0xFC) as u8;
        Some((
            Self {
                bus,
                device,
                function,
            },
            reg,
        ))
    }
}

impl fmt::Display for PciAddress {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:02x}:{:02x}.{}", self.bus, self.device, self.function)
    }
}

/// Address space kind decoded by a 32-bit PCI Base Address Register.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BarKind {
    Memory32 { prefetchable: bool },
    Io,
}

impl BarKind {
    const fn type_bits(self) -> u32 {
        match self {
            Self::Memory32 { prefetchable } => {
                if prefetchable {
                    0x8
                } else {
                    0x0
                }
            }
            Self::Io => 0x1,
        }
    }

    const fn addr_mask(self) -> u32 {
        match self {
            Self::Memory32 { .. } => !0xF,
            Self::Io => !0x3,
        }
    }
}

/// Static declaration of one PCI Base Address Register (`BAR0..=BAR5`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BarSpec {
    /// BAR slot index (`0..6`).
    pub index: u8,
    pub kind: BarKind,
    /// Power-of-two region size in bytes (`>= 16` for memory, `>= 4` for I/O).
    pub size: u32,
}

/// Static identity fields used to initialize a [`PciConfigSpace`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciHeaderInit {
    pub vendor_id: u16,
    pub device_id: u16,
    pub revision_id: u8,
    pub prog_if: u8,
    pub subclass: u8,
    pub class_code: u8,
    pub header_type: u8,
    pub subsystem_vendor_id: u16,
    pub subsystem_id: u16,
    pub interrupt_pin: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct BarEntry {
    kind: BarKind,
    size: u32,
    raw: u32,
}

impl BarEntry {
    fn new(kind: BarKind, size: u32) -> Self {
        assert!(
            size.is_power_of_two(),
            "PCI BAR size must be a power of two"
        );
        let min_size = match kind {
            BarKind::Memory32 { .. } => 16,
            BarKind::Io => 4,
        };
        assert!(size >= min_size, "PCI BAR size below minimum alignment");
        Self {
            kind,
            size,
            raw: kind.type_bits(),
        }
    }

    fn write_u32(&mut self, value: u32) {
        let mask = !(self.size - 1) & self.kind.addr_mask();
        self.raw = (value & mask) | self.kind.type_bits();
    }

    fn reset(&mut self) {
        self.raw = self.kind.type_bits();
    }

    fn base_addr(&self) -> u32 {
        self.raw & self.kind.addr_mask()
    }

    /// Returns the active decoded range if enabled by `command` and not in a sizing probe state.
    fn active_range(&self, command: u16) -> Option<AddrRange> {
        let enabled = match self.kind {
            BarKind::Memory32 { .. } => (command & CMD_MEM_ENABLE) != 0,
            BarKind::Io => (command & CMD_IO_ENABLE) != 0,
        };
        if !enabled {
            return None;
        }
        let base = self.base_addr();
        let probe_mask = !(self.size - 1) & self.kind.addr_mask();
        if base == 0 || base == probe_mask {
            return None;
        }
        AddrRange::new(u64::from(base), u64::from(self.size))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct RomBarEntry {
    size: u32,
    raw: u32,
}

impl RomBarEntry {
    fn new(size: u32) -> Self {
        assert!(
            size.is_power_of_two() && size >= 2048,
            "PCI Expansion ROM size must be power-of-two >= 2048"
        );
        Self { size, raw: 0 }
    }

    fn write_u32(&mut self, value: u32) {
        let mask = !(self.size - 1) & !0x7FF;
        self.raw = (value & mask) | (value & 1);
    }

    fn reset(&mut self) {
        self.raw = 0;
    }

    fn active_range(&self, command: u16) -> Option<AddrRange> {
        if (command & CMD_MEM_ENABLE) == 0 || (self.raw & 1) == 0 {
            return None;
        }
        let base = self.raw & !0x7FF;
        let probe_mask = !(self.size - 1) & !0x7FF;
        if base == 0 || base == probe_mask {
            return None;
        }
        AddrRange::new(u64::from(base), u64::from(self.size))
    }
}

/// Standard 256-byte little-endian PCI Type 0 configuration space with automatic BAR sizing.
#[derive(Debug, Clone)]
pub struct PciConfigSpace {
    regs: [u8; 256],
    init: PciHeaderInit,
    command_writable_mask: u16,
    bars: [Option<BarEntry>; 6],
    rom_bar: Option<RomBarEntry>,
}

impl PciConfigSpace {
    pub fn new(init: PciHeaderInit, bars: &[BarSpec], expansion_rom_size: Option<u32>) -> Self {
        let mut bar_slots = [None; 6];
        for &spec in bars {
            assert!(spec.index < 6, "PCI BAR index must be 0..6");
            bar_slots[spec.index as usize] = Some(BarEntry::new(spec.kind, spec.size));
        }
        let rom_bar = expansion_rom_size.map(RomBarEntry::new);

        let mut cfg = Self {
            regs: [0; 256],
            init,
            command_writable_mask: 0x0147, // IO | MEM | BUS_MASTER | PARITY | SERR
            bars: bar_slots,
            rom_bar,
        };
        cfg.reset();
        cfg
    }

    /// Overrides which `Command` register bits are writable by guest software.
    pub fn set_command_writable_mask(&mut self, mask: u16) {
        self.command_writable_mask = mask;
    }

    /// Resets standard PCI header fields, BARs, and Expansion ROM BAR to power-on values.
    pub fn reset(&mut self) {
        self.regs = [0; 256];
        self.write_raw_u16(0x00, self.init.vendor_id);
        self.write_raw_u16(0x02, self.init.device_id);
        self.regs[0x08] = self.init.revision_id;
        self.regs[0x09] = self.init.prog_if;
        self.regs[0x0A] = self.init.subclass;
        self.regs[0x0B] = self.init.class_code;
        self.regs[0x0E] = self.init.header_type;
        self.write_raw_u16(0x2C, self.init.subsystem_vendor_id);
        self.write_raw_u16(0x2E, self.init.subsystem_id);
        self.regs[0x3D] = self.init.interrupt_pin;

        for (i, slot) in self.bars.iter_mut().enumerate() {
            if let Some(bar) = slot {
                bar.reset();
                write_u32_le(&mut self.regs, 0x10 + i * 4, bar.raw);
            }
        }
        if let Some(rom) = &mut self.rom_bar {
            rom.reset();
            write_u32_le(&mut self.regs, 0x30, rom.raw);
        }
    }

    pub fn command(&self) -> u16 {
        self.read_raw_u16(0x04)
    }

    pub fn status(&self) -> u16 {
        self.read_raw_u16(0x06)
    }

    /// Directly sets a raw byte in configuration space (intended for device-specific init/regs).
    pub fn set_raw_u8(&mut self, offset: u8, val: u8) {
        self.regs[offset as usize] = val;
    }

    pub fn set_raw_u16(&mut self, offset: u8, val: u16) {
        self.write_raw_u16(offset as usize, val);
    }

    pub fn set_raw_u32(&mut self, offset: u8, val: u32) {
        self.write_raw_u32(offset as usize, val);
    }

    pub fn raw_bytes(&self) -> &[u8; 256] {
        &self.regs
    }

    /// Reads 1, 2, or 4 little-endian bytes starting at configuration `offset`.
    pub fn read(&self, offset: u8, size: AccessSize) -> u32 {
        let idx = offset as usize;
        match size {
            AccessSize::U8 => u32::from(self.regs[idx]),
            AccessSize::U16 => {
                if idx + 2 <= 256 {
                    u32::from(self.read_raw_u16(idx))
                } else {
                    0xFFFF
                }
            }
            AccessSize::U32 => {
                if idx + 4 <= 256 {
                    self.read_raw_u32(idx)
                } else {
                    0xFFFF_FFFF
                }
            }
            AccessSize::U64 => 0xFFFF_FFFF,
        }
    }

    /// Writes 1, 2, or 4 little-endian bytes starting at configuration `offset`, enforcing
    /// read-only header fields, Status W1C bits, and BAR sizing masks.
    pub fn write(&mut self, offset: u8, size: AccessSize, value: u32) {
        let len = match size {
            AccessSize::U8 => 1,
            AccessSize::U16 => 2,
            AccessSize::U32 => 4,
            AccessSize::U64 => return,
        };
        let bytes = value.to_le_bytes();
        let start = offset as usize;
        if start + len > 256 {
            return;
        }

        // Apply byte-by-byte into aligned register handlers so sub-word writes work cleanly.
        let mut bar_dirty = [false; 6];
        let mut rom_dirty = false;
        for (i, &b) in bytes[..len].iter().enumerate() {
            let reg = start + i;
            match reg {
                // Command register (0x04..=0x05)
                0x04 => {
                    let mask = self.command_writable_mask as u8;
                    self.regs[0x04] = (self.regs[0x04] & !mask) | (b & mask);
                }
                0x05 => {
                    let mask = (self.command_writable_mask >> 8) as u8;
                    self.regs[0x05] = (self.regs[0x05] & !mask) | (b & mask);
                }
                // Status register (0x06..=0x07): upper bits are W1C
                0x06 => {
                    let w1c = STATUS_W1C_MASK as u8;
                    self.regs[0x06] &= !(b & w1c);
                }
                0x07 => {
                    let w1c = (STATUS_W1C_MASK >> 8) as u8;
                    self.regs[0x07] &= !(b & w1c);
                }
                // Cache Line Size (0x0C), Latency Timer (0x0D), Interrupt Line (0x3C)
                0x0C | 0x0D | 0x3C => self.regs[reg] = b,
                // BAR0..BAR5 (0x10..=0x27)
                0x10..=0x27 => {
                    let bar_idx = (reg - 0x10) / 4;
                    if self.bars[bar_idx].is_some() {
                        self.regs[reg] = b;
                        bar_dirty[bar_idx] = true;
                    }
                }
                // Expansion ROM BAR (0x30..=0x33)
                0x30..=0x33 => {
                    if self.rom_bar.is_some() {
                        self.regs[reg] = b;
                        rom_dirty = true;
                    }
                }
                // Device-specific config space (0x40..=0xFF)
                0x40..=0xFF => self.regs[reg] = b,
                // Read-only standard header fields ignore writes.
                _ => {}
            }
        }

        for (i, dirty) in bar_dirty.into_iter().enumerate() {
            if dirty && let Some(bar) = &mut self.bars[i] {
                let raw = read_u32_le(&self.regs, 0x10 + i * 4);
                bar.write_u32(raw);
                write_u32_le(&mut self.regs, 0x10 + i * 4, bar.raw);
            }
        }
        if rom_dirty && let Some(rom) = &mut self.rom_bar {
            let raw = read_u32_le(&self.regs, 0x30);
            rom.write_u32(raw);
            write_u32_le(&mut self.regs, 0x30, rom.raw);
        }
    }

    /// Returns the active decoded address range of BAR `index` (`0..6`), if enabled.
    pub fn active_bar_range(&self, index: u8) -> Option<(BarKind, AddrRange)> {
        let bar = self.bars.get(index as usize)?.as_ref()?;
        let range = bar.active_range(self.command())?;
        Some((bar.kind, range))
    }

    /// Returns the active decoded range of the Expansion ROM BAR, if enabled.
    pub fn active_rom_range(&self) -> Option<AddrRange> {
        self.rom_bar.as_ref()?.active_range(self.command())
    }

    fn read_raw_u16(&self, idx: usize) -> u16 {
        u16::from_le_bytes([self.regs[idx], self.regs[idx + 1]])
    }

    fn read_raw_u32(&self, idx: usize) -> u32 {
        u32::from_le_bytes([
            self.regs[idx],
            self.regs[idx + 1],
            self.regs[idx + 2],
            self.regs[idx + 3],
        ])
    }

    fn write_raw_u16(&mut self, idx: usize, val: u16) {
        self.regs[idx..idx + 2].copy_from_slice(&val.to_le_bytes());
    }

    fn write_raw_u32(&mut self, idx: usize, val: u32) {
        write_u32_le(&mut self.regs, idx, val);
    }
}

fn read_u32_le(regs: &[u8; 256], idx: usize) -> u32 {
    u32::from_le_bytes([regs[idx], regs[idx + 1], regs[idx + 2], regs[idx + 3]])
}

fn write_u32_le(regs: &mut [u8; 256], idx: usize, val: u32) {
    regs[idx..idx + 4].copy_from_slice(&val.to_le_bytes());
}

impl Snapshotable for PciConfigSpace {
    fn snapshot_id(&self) -> &'static str {
        "pci.config_space"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_bytes(&self.regs)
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
        if bytes.len() != 256 {
            return Err(SnapshotError::CorruptData(
                "pci config space must be 256 bytes",
            ));
        }
        self.regs.copy_from_slice(&bytes);
        for (i, slot) in self.bars.iter_mut().enumerate() {
            if let Some(bar) = slot {
                let raw = read_u32_le(&self.regs, 0x10 + i * 4);
                bar.write_u32(raw);
            }
        }
        if let Some(rom) = &mut self.rom_bar {
            let raw = read_u32_le(&self.regs, 0x30);
            rom.write_u32(raw);
        }
        Ok(())
    }
}

/// Hardware contract implemented by all PCI functions attached to a [`bus::PciBus`].
///
/// All register values passed into and returned from `PciDevice` methods are host-native
/// little-endian PCI values; any 60x big-endian byte-lane conversion belongs in the host bridge.
pub trait PciDevice: Snapshotable + Send {
    fn config(&self) -> &PciConfigSpace;

    fn config_mut(&mut self) -> &mut PciConfigSpace;

    fn read_config(&mut self, offset: u8, size: AccessSize) -> u32 {
        self.config().read(offset, size)
    }

    fn write_config(&mut self, offset: u8, size: AccessSize, value: u32) {
        self.config_mut().write(offset, size, value);
    }

    fn read_bar(&mut self, bar_index: u8, offset: u64, size: AccessSize) -> BusResult<u64> {
        let _ = (bar_index, offset, size);
        Ok(size.mask())
    }

    fn write_bar(
        &mut self,
        bar_index: u8,
        offset: u64,
        size: AccessSize,
        value: u64,
    ) -> BusResult<()> {
        let _ = (bar_index, offset, size, value);
        Ok(())
    }

    fn read_rom(&mut self, offset: u64, size: AccessSize) -> BusResult<u64> {
        let _ = (offset, size);
        Ok(size.mask())
    }

    fn reset(&mut self, _hard: bool) {
        self.config_mut().reset();
    }

    /// Updates the device's cached virtual timestamp without running deadline/host-I/O polling.
    fn set_now(&mut self, _now: VirtTime) {}

    /// Returns `true` (and clears the flag) if a recent register read armed or changed an internal
    /// virtual-time deadline (such as ATA PIO sector-completion `INTRQ` latency).
    fn take_deadline_dirty(&mut self) -> bool {
        false
    }

    /// Advances device timers and polls external host I/O up to virtual timestamp `now`.
    fn tick(&mut self, _now: VirtTime) {}

    /// Returns the earliest `VirtTime` at which this device expects to fire a timer or event.
    fn next_deadline(&self, _now: VirtTime) -> Option<VirtTime> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_header() -> PciHeaderInit {
        PciHeaderInit {
            vendor_id: 0x106B,
            device_id: 0x0010,
            revision_id: 0x01,
            prog_if: 0x00,
            subclass: 0x00,
            class_code: 0xFF,
            header_type: 0x00,
            subsystem_vendor_id: 0x0000,
            subsystem_id: 0x0000,
            interrupt_pin: 1,
        }
    }

    #[test]
    fn config_addr_roundtrip_and_enable_bit() {
        let addr = PciAddress::new(0, 16, 0).unwrap();
        let word = addr.encode_config_addr(0x14);
        assert_eq!(word, 0x8000_8014);
        assert_eq!(PciAddress::from_config_addr(word), Some((addr, 0x14)));
        assert_eq!(PciAddress::from_config_addr(word & !0x8000_0000), None);
        assert_eq!(PciAddress::new(0, 32, 0), None);
        assert_eq!(PciAddress::new(0, 0, 8), None);
    }

    #[test]
    fn bar_sizing_probe_activation_and_readonly_header_protection() {
        let bars = [
            BarSpec {
                index: 0,
                kind: BarKind::Memory32 {
                    prefetchable: false,
                },
                size: 0x0008_0000, // 512 KiB (Heathrow size)
            },
            BarSpec {
                index: 1,
                kind: BarKind::Io,
                size: 0x100,
            },
        ];
        let mut cfg = PciConfigSpace::new(sample_header(), &bars, Some(0x1_0000));

        // Vendor/Device ID is read-only.
        cfg.write(0x00, AccessSize::U32, 0x1234_5678);
        assert_eq!(cfg.read(0x00, AccessSize::U32), 0x0010_106B);

        // Standard PCI BAR0 sizing probe: write 0xFFFF_FFFF, read back 0xFFF8_0000.
        cfg.write(0x10, AccessSize::U32, 0xFFFF_FFFF);
        assert_eq!(cfg.read(0x10, AccessSize::U32), 0xFFF8_0000);
        // Sizing probe must not activate a decoded range even if MEM enable is toggled.
        cfg.write(
            0x04,
            AccessSize::U16,
            u32::from(CMD_MEM_ENABLE | CMD_IO_ENABLE),
        );
        assert_eq!(cfg.active_bar_range(0), None);

        // Assign real PCI addresses to BAR0, BAR1, and Expansion ROM BAR.
        cfg.write(0x10, AccessSize::U32, 0xF300_0000);
        assert_eq!(
            cfg.active_bar_range(0),
            Some((
                BarKind::Memory32 {
                    prefetchable: false
                },
                AddrRange::new(0xF300_0000, 0x0008_0000).unwrap()
            ))
        );

        cfg.write(0x14, AccessSize::U32, 0x0000_0400);
        assert_eq!(cfg.read(0x14, AccessSize::U32), 0x0000_0401);
        assert_eq!(
            cfg.active_bar_range(1),
            Some((BarKind::Io, AddrRange::new(0x400, 0x100).unwrap()))
        );

        // Expansion ROM BAR decodes only when bit 0 and Command[MEM] are both set.
        cfg.write(0x30, AccessSize::U32, 0x8010_0000);
        assert_eq!(cfg.active_rom_range(), None);
        cfg.write(0x30, AccessSize::U32, 0x8010_0001);
        assert_eq!(
            cfg.active_rom_range(),
            Some(AddrRange::new(0x8010_0000, 0x1_0000).unwrap())
        );

        // Status W1C clears only written 1 bits in upper byte.
        cfg.set_raw_u16(0x06, 0xA000);
        cfg.write(0x06, AccessSize::U16, 0x2000);
        assert_eq!(cfg.status(), 0x8000);
    }
}
