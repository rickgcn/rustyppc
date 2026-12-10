//! Power Macintosh G3 (Beige) — Gossamer Rev B/C board (`apple.gossamer-rev-bc`,
//! `G3DEVNOTE`, `MPC106UM Table 3-4`).
//!
//! Wires an `MPC750` processor (`266.67 MHz`, `66.67 MHz` 60x bus, `16.67 MHz` timebase),
//! `32..=768 MiB` SDRAM across 3 DIMM slots, a 4 MiB Old World system ROM mapped at
//! `0xFFC0_0000..0x1_0000_0000` (with 8 MiB `RCS0#` low-half mirror at
//! `0xFF80_0000..0xFFC0_0000`), an `MPC106` Grackle host bridge (Address Map B), an Apple
//! Heathrow Mac I/O ASIC at PCI `00:10.0` providing 64-line IRQ dispatch, `Z85C30` ESCC serial,
//! `VIA1` + Apple `Cuda` (`ADB`/RTC/PRAM/Power), and 8 KiB NVRAM, and an onboard ATI 3D RAGE PRO
//! display controller at PCI `00:12.0` (`6 MiB` SGRAM, Heathrow `IRQ 22`).
//!
//! # Unimplemented Hardware Scope
//!
//! - **PCI expansion slots (`pci-slot-a/b/c`)**: Declared in [`GOSSAMER_DESCRIPTOR`] for
//!   configuration validation; pluggable PCI device instantiation will be wired once optional
//!   expansion cards are added to `rustyppc-devices`.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use rustyppc_core::addr::{AddrRange, PhysAddr};
use rustyppc_core::bus::{BusFault, BusResult, DmaBus, MemoryBus, MmioDevice};
use rustyppc_core::endian::{self, AccessSize};
use rustyppc_core::irq::CpuId;
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::{ClockDomain, VirtTime};
use rustyppc_cpu::cpu::{Cpu, StepStatus};
use rustyppc_cpu::ppc::exception::msr;
use rustyppc_cpu::ppc::{Ppc32Cpu, mpc750};
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};
use rustyppc_devices::adb::AdbBus;
use rustyppc_devices::adb::keyboard::AdbKeyboard;
use rustyppc_devices::adb::mouse::AdbMouse;
use rustyppc_devices::bridge::grackle::{
    DEFAULT_REVISION_ID, Grackle, config_addr_range, config_data_range, pci_io_range,
    pci_low_mem_range, pci_mem_range,
};
use rustyppc_devices::i2c::I2cBus;
use rustyppc_devices::i2c::spd::SdramSpdEeprom;
use rustyppc_devices::i2c::tda7433::{TDA7433_ADDR7, Tda7433};
use rustyppc_devices::input::HostInputEvent;
use rustyppc_devices::irq::heathrow::{HeathrowIrq, line};
use rustyppc_devices::macio::heathrow::{HEATHROW_PCI_ADDR, Heathrow, HeathrowConfig};
use rustyppc_devices::macio::nvram::HeathrowNvram;
use rustyppc_devices::net::bmac::{BMac, DEFAULT_MAC_ADDRESS};
use rustyppc_devices::net::{NetBackend, NullNet};
use rustyppc_devices::pmu::PowerSink;
use rustyppc_devices::pmu::cuda::{DEFAULT_RTC_MAC_SECS, PRAM_SIZE};
use rustyppc_devices::serial::{NullSerial, SerialBackend};
use rustyppc_devices::storage::BlockBackend;
use rustyppc_devices::storage::apple_ide::{AppleIdeChannel, IdeDevice};
use rustyppc_devices::storage::ata::AtaDisk;
use rustyppc_devices::storage::atapi::AtapiCdrom;
use rustyppc_devices::storage::mesh::MeshScsi;
use rustyppc_devices::storage::scsi::{SCSI_MAX_TARGETS, ScsiCdrom, ScsiDevice, ScsiDisk};
use rustyppc_devices::storage::swim3::Swim3;
use rustyppc_devices::video::NullDisplay;
use rustyppc_devices::video::ati_rage_pro::{
    ATI_RAGE_PRO_PCI_ADDR, AtiRagePro, AtiRageProConfig, RageProVramSize,
};
use rustyppc_devices::video::monitor::MonitorPreset;

use crate::catalog::device::{BusKind, DeviceCategory, ParamValue};
use crate::catalog::machine::{
    CpuTopology, MachineDescriptor, MachineFamily, MachineId, MemoryTopology, RomSpec,
    SlotDescriptor,
};
use crate::catalog::storage::{
    ATA_DISK_ID, ATAPI_CDROM_ID, FLOPPY_DRIVE_ID, SCSI_CDROM_ID, SCSI_DISK_ID,
};
use crate::catalog::video::{ATI_RAGE_PRO_ID, ONBOARD_VIDEO_SLOT};
use crate::machine::{
    BatchOutcome, BuildError, BuildResources, Machine, MachineBuilder, StepOutcome,
};
use crate::runtime::address_space::AddressSpace;
use crate::runtime::memory::GuestMemory;
use crate::runtime::power::PowerControl;
use crate::spec::MachineSpec;

/// Stable machine registry identifier for Power Macintosh G3 (Beige) Rev B/C.
pub const GOSSAMER_ID: MachineId = MachineId("apple.gossamer-rev-bc");

/// Slot identifier for Gossamer's onboard Heathrow `BMAC` 10Base-T Ethernet interface.
pub const GOSSAMER_ETH_SLOT: &str = "ethernet0";

/// Slot identifier for Gossamer's onboard Heathrow `SWIM3` 1.44 MB internal floppy drive.
pub const GOSSAMER_FLOPPY_SLOT: &str = "floppy-0";

/// Expected size of the Old World Gossamer system ROM image (4 MiB).
pub const GOSSAMER_ROM_SIZE: usize = 4 * 1024 * 1024;

const BOARD_ID_BASE: u64 = 0xFF00_0000;
const BOARD_ID_SIZE: u64 = 0x10;
/// Gossamer Rev B/C board strap register at `0xFF00_0004`:
/// SWIM3 floppy strap (bit 15 = `1`), desktop family (`0x3`), SDRAM, Audio I/O personality,
/// and `66.82 MHz` bus strap (`bits 3:1 = 6`).
const GOSSAMER_BOARD_ID: u16 = 0xB00C;
/// Base 7-bit `I2C` slave address for Gossamer's three `SDRAM` `DIMM` `SPD` `EEPROM`s (`0x50..=0x52`).
const DIMM_SPD_BASE_ADDR7: u8 = 0x50;

const ROM_MIRROR_BASE: u64 = 0xFF80_0000;
const ROM_MAIN_BASE: u64 = 0xFFC0_0000;

/// 266.67 MHz CPU core clock (`4:1` ratio on a `66.67 MHz` 60x bus; `PLL_CFG = 0b1010`).
const CPU_CLOCK: ClockDomain = match ClockDomain::new(800_000_000, 3) {
    Some(c) => c,
    None => unreachable!(),
};
const BUS_CLOCK: ClockDomain = match ClockDomain::new(200_000_000, 3) {
    Some(c) => c,
    None => unreachable!(),
};
const TIMEBASE_CLOCK: ClockDomain = match ClockDomain::new(50_000_000, 3) {
    Some(c) => c,
    None => unreachable!(),
};
const GOSSAMER_PLL_4X: u8 = 0b1010;

const IDE_SLOT_IDS: [[&str; 2]; 2] = [["ide0-master", "ide0-slave"], ["ide1-master", "ide1-slave"]];
const SCSI_SLOT_IDS: [&str; SCSI_MAX_TARGETS] = [
    "scsi-0", "scsi-1", "scsi-2", "scsi-3", "scsi-4", "scsi-5", "scsi-6",
];

fn decode_ide_slot(slot_id: &str) -> Option<(usize, usize)> {
    for (bus_id, devs) in IDE_SLOT_IDS.iter().enumerate() {
        for (dev_id, &id) in devs.iter().enumerate() {
            if slot_id == id {
                return Some((bus_id, dev_id));
            }
        }
    }
    None
}

fn decode_scsi_slot(slot_id: &str) -> Option<usize> {
    SCSI_SLOT_IDS.iter().position(|&id| id == slot_id)
}

const GOSSAMER_SLOTS: [SlotDescriptor; 16] = [
    SlotDescriptor {
        id: ONBOARD_VIDEO_SLOT,
        label: "Onboard Video",
        bus: BusKind::ONBOARD,
        allowed_categories: &[DeviceCategory::Video],
        required: false,
    },
    SlotDescriptor {
        id: GOSSAMER_FLOPPY_SLOT,
        label: "Internal Floppy Drive",
        bus: BusKind::FLOPPY,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: IDE_SLOT_IDS[0][0],
        label: "Internal IDE 0 Master",
        bus: BusKind::IDE,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: IDE_SLOT_IDS[0][1],
        label: "Internal IDE 0 Slave",
        bus: BusKind::IDE,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: IDE_SLOT_IDS[1][0],
        label: "Internal IDE 1 Master",
        bus: BusKind::IDE,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: IDE_SLOT_IDS[1][1],
        label: "Internal IDE 1 Slave",
        bus: BusKind::IDE,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: SCSI_SLOT_IDS[0],
        label: "SCSI Bus ID 0",
        bus: BusKind::SCSI,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: SCSI_SLOT_IDS[1],
        label: "SCSI Bus ID 1",
        bus: BusKind::SCSI,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: SCSI_SLOT_IDS[2],
        label: "SCSI Bus ID 2",
        bus: BusKind::SCSI,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: SCSI_SLOT_IDS[3],
        label: "SCSI Bus ID 3",
        bus: BusKind::SCSI,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: SCSI_SLOT_IDS[4],
        label: "SCSI Bus ID 4",
        bus: BusKind::SCSI,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: SCSI_SLOT_IDS[5],
        label: "SCSI Bus ID 5",
        bus: BusKind::SCSI,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: SCSI_SLOT_IDS[6],
        label: "SCSI Bus ID 6",
        bus: BusKind::SCSI,
        allowed_categories: &[DeviceCategory::Storage],
        required: false,
    },
    SlotDescriptor {
        id: "pci-slot-a",
        label: "PCI Slot A (32-bit, 33 MHz)",
        bus: BusKind::PCI32,
        allowed_categories: &[],
        required: false,
    },
    SlotDescriptor {
        id: "pci-slot-b",
        label: "PCI Slot B (32-bit, 33 MHz)",
        bus: BusKind::PCI32,
        allowed_categories: &[],
        required: false,
    },
    SlotDescriptor {
        id: "pci-slot-c",
        label: "PCI Slot C (32-bit, 33 MHz)",
        bus: BusKind::PCI32,
        allowed_categories: &[],
        required: false,
    },
];

/// Declarative hardware blueprint for Power Macintosh G3 (Beige) Rev B/C (`G3DEVNOTE`).
pub const GOSSAMER_DESCRIPTOR: MachineDescriptor = MachineDescriptor {
    id: GOSSAMER_ID,
    name: "Power Macintosh G3 (Beige) - Gossamer Rev B/C",
    year: 1998,
    family: MachineFamily::OldWorld,
    cpu: CpuTopology {
        allowed_models: &["mpc750"],
        min_cpus: 1,
        max_cpus: 1,
        default_bus_clock: BUS_CLOCK,
        default_timebase_clock: TIMEBASE_CLOCK,
    },
    memory: MemoryTopology {
        dimm_slots: 3,
        allowed_dimm_mib: &[0, 8, 16, 32, 64, 128, 256],
        min_total_mib: 32,
        max_total_mib: 768,
    },
    rom: RomSpec {
        label: "4 MiB Old World System ROM",
        allowed_sizes: &[GOSSAMER_ROM_SIZE],
        required: true,
    },
    slots: &GOSSAMER_SLOTS,
};

/// Read-only Gossamer motherboard configuration / personality ID strap register (`0xFF00_0004`).
struct GossamerBoardId {
    id: u16,
}

impl Snapshotable for GossamerBoardId {
    fn snapshot_id(&self) -> &'static str {
        "boards.gossamer.board_id"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u16(self.id)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.id = reader.read_u16()?;
        Ok(())
    }
}

impl MmioDevice for GossamerBoardId {
    fn read(&mut self, offset: u64, size: AccessSize) -> BusResult<u64> {
        let mut regs = [0u8; 16];
        regs[4..6].copy_from_slice(&self.id.to_be_bytes());
        let pos = offset as usize;
        let end = pos + size.byte_len();
        let slice = regs.get(pos..end).ok_or(BusFault::Unmapped)?;
        Ok(endian::read_be(slice, size))
    }

    fn write(&mut self, _offset: u64, _size: AccessSize, _value: u64) -> BusResult<()> {
        Ok(())
    }

    fn reset(&mut self, _hard: bool) {}
}

/// Converts Gossamer 266.67 MHz (`800_000_000 / 3` Hz) core cycles to exact ceiling nanoseconds,
/// matching `CPU_CLOCK.time_for_ticks(cycles)` without `u128` division on the hot path.
#[inline(always)]
const fn cpu_cycles_to_ns(cycles: u64) -> VirtTime {
    const FAST_LIMIT: u64 = (u64::MAX - 3) / 15;
    if cycles <= FAST_LIMIT {
        VirtTime::from_nanos((cycles * 15 + 3) >> 2)
    } else {
        CPU_CLOCK.time_for_ticks(cycles)
    }
}

/// Returns the earliest core cycle `c` for which `cpu_cycles_to_ns(c).as_nanos() >= deadline_ns`.
#[inline]
const fn deadline_ns_to_cpu_cycles(deadline_ns: u64) -> u64 {
    if deadline_ns == 0 {
        return 0;
    }
    if deadline_ns == u64::MAX {
        return u64::MAX;
    }
    let cycles = ((deadline_ns as u128) * 4 + 11) / 15;
    if cycles > u64::MAX as u128 {
        u64::MAX
    } else {
        cycles as u64
    }
}

/// Direct RAM/ROM bus adapter used inside [`GossamerBoard::step_batch`].
///
/// Routes installed SDRAM and the 8 MiB `RCS0#` ROM window directly without scanning
/// [`AddressSpace`]. Any other physical access synchronizes the board's exact pre-instruction
/// virtual timestamp into [`HeathrowIrq`] and [`Grackle`] before forwarding to [`AddressSpace`]
/// and sets `mmio_touched` so the batch loop refreshes device deadlines immediately.
struct GossamerBus<'a> {
    ram: &'a GuestMemory,
    ram_len: u64,
    rom: &'a [u8],
    bus: &'a mut AddressSpace,
    grackle: &'a Grackle,
    irq: &'a HeathrowIrq,
    now: VirtTime,
    cpu_cycles: u64,
    mmio_touched: bool,
}

impl GossamerBus<'_> {
    #[cold]
    #[inline(never)]
    fn sync_mmio(&mut self) {
        let target = cpu_cycles_to_ns(self.cpu_cycles);
        if target > self.now {
            self.now = target;
        }
        self.irq.set_now(self.now);
        self.grackle.set_now(self.now);
        self.mmio_touched = true;
    }

    #[cold]
    #[inline(never)]
    fn read_u8_mmio(&mut self, addr: PhysAddr) -> BusResult<u8> {
        self.sync_mmio();
        self.bus.read_u8(addr)
    }

    #[cold]
    #[inline(never)]
    fn read_u16_mmio(&mut self, addr: PhysAddr) -> BusResult<u16> {
        self.sync_mmio();
        self.bus.read_u16(addr)
    }

    #[cold]
    #[inline(never)]
    fn read_u32_mmio(&mut self, addr: PhysAddr) -> BusResult<u32> {
        self.sync_mmio();
        self.bus.read_u32(addr)
    }

    #[cold]
    #[inline(never)]
    fn read_u64_mmio(&mut self, addr: PhysAddr) -> BusResult<u64> {
        self.sync_mmio();
        self.bus.read_u64(addr)
    }

    #[cold]
    #[inline(never)]
    fn write_u8_mmio(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
        self.sync_mmio();
        self.bus.write_u8(addr, val)
    }

    #[cold]
    #[inline(never)]
    fn write_u16_mmio(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
        self.sync_mmio();
        self.bus.write_u16(addr, val)
    }

    #[cold]
    #[inline(never)]
    fn write_u32_mmio(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
        self.sync_mmio();
        self.bus.write_u32(addr, val)
    }

    #[cold]
    #[inline(never)]
    fn write_u64_mmio(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
        self.sync_mmio();
        self.bus.write_u64(addr, val)
    }
}

impl MemoryBus for GossamerBus<'_> {
    #[inline(always)]
    fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8> {
        let pa = addr.raw();
        if pa < self.ram_len {
            return self.ram.read_u8_at(pa as usize);
        }
        if (ROM_MIRROR_BASE..=0xFFFF_FFFF).contains(&pa) {
            let off = (pa as usize) & (GOSSAMER_ROM_SIZE - 1);
            if let Some(&b) = self.rom.get(off) {
                return Ok(b);
            }
        }
        self.read_u8_mmio(addr)
    }

    #[inline(always)]
    fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16> {
        let pa = addr.raw();
        if pa.checked_add(2).is_some_and(|end| end <= self.ram_len) {
            return self.ram.read_u16_be_at(pa as usize);
        }
        if pa >= ROM_MIRROR_BASE && pa.checked_add(2).is_some_and(|end| end <= 0x1_0000_0000) {
            let off = (pa as usize) & (GOSSAMER_ROM_SIZE - 1);
            if let Some(s) = self.rom.get(off..).and_then(|t| t.get(..2)) {
                return Ok(u16::from_be_bytes([s[0], s[1]]));
            }
        }
        self.read_u16_mmio(addr)
    }

    #[inline(always)]
    fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
        let pa = addr.raw();
        if pa.checked_add(4).is_some_and(|end| end <= self.ram_len) {
            return self.ram.read_u32_be_at(pa as usize);
        }
        if pa >= ROM_MIRROR_BASE && pa.checked_add(4).is_some_and(|end| end <= 0x1_0000_0000) {
            let off = (pa as usize) & (GOSSAMER_ROM_SIZE - 1);
            if let Some(s) = self.rom.get(off..).and_then(|t| t.get(..4)) {
                return Ok(u32::from_be_bytes([s[0], s[1], s[2], s[3]]));
            }
        }
        self.read_u32_mmio(addr)
    }

    #[inline(always)]
    fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64> {
        let pa = addr.raw();
        if pa.checked_add(8).is_some_and(|end| end <= self.ram_len) {
            return self.ram.read_u64_be_at(pa as usize);
        }
        if pa >= ROM_MIRROR_BASE && pa.checked_add(8).is_some_and(|end| end <= 0x1_0000_0000) {
            let off = (pa as usize) & (GOSSAMER_ROM_SIZE - 1);
            if let Some(s) = self.rom.get(off..).and_then(|t| t.get(..8)) {
                return Ok(u64::from_be_bytes([
                    s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
                ]));
            }
        }
        self.read_u64_mmio(addr)
    }

    #[inline(always)]
    fn write_u8(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
        let pa = addr.raw();
        if pa < self.ram_len {
            return self.ram.write_u8_at(pa as usize, val);
        }
        if (ROM_MIRROR_BASE..=0xFFFF_FFFF).contains(&pa) {
            return Ok(());
        }
        self.write_u8_mmio(addr, val)
    }

    #[inline(always)]
    fn write_u16(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
        let pa = addr.raw();
        if pa.checked_add(2).is_some_and(|end| end <= self.ram_len) {
            return self.ram.write_u16_be_at(pa as usize, val);
        }
        if pa >= ROM_MIRROR_BASE && pa.checked_add(2).is_some_and(|end| end <= 0x1_0000_0000) {
            return Ok(());
        }
        self.write_u16_mmio(addr, val)
    }

    #[inline(always)]
    fn write_u32(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
        let pa = addr.raw();
        if pa.checked_add(4).is_some_and(|end| end <= self.ram_len) {
            return self.ram.write_u32_be_at(pa as usize, val);
        }
        if pa >= ROM_MIRROR_BASE && pa.checked_add(4).is_some_and(|end| end <= 0x1_0000_0000) {
            return Ok(());
        }
        self.write_u32_mmio(addr, val)
    }

    #[inline(always)]
    fn write_u64(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
        let pa = addr.raw();
        if pa.checked_add(8).is_some_and(|end| end <= self.ram_len) {
            return self.ram.write_u64_be_at(pa as usize, val);
        }
        if pa >= ROM_MIRROR_BASE && pa.checked_add(8).is_some_and(|end| end <= 0x1_0000_0000) {
            return Ok(());
        }
        self.write_u64_mmio(addr, val)
    }
}

/// Executable Power Macintosh G3 (Beige) board instance.
pub struct GossamerBoard {
    cpu: Cpu,
    ram: Arc<GuestMemory>,
    rom: Arc<[u8]>,
    bus: AddressSpace,
    grackle: Grackle,
    irq: Arc<HeathrowIrq>,
    power: Arc<PowerControl>,
    io_wake: Arc<AtomicBool>,
    adb_bus: Arc<Mutex<AdbBus>>,
    ide_channels: [Arc<Mutex<AppleIdeChannel>>; 2],
    mesh: Arc<Mutex<MeshScsi>>,
    swim3: Arc<Mutex<Swim3>>,
    has_removable_drive: bool,
    bmac: Arc<Mutex<BMac>>,
    nvram: Arc<Mutex<HeathrowNvram>>,
    pram: Arc<Mutex<[u8; PRAM_SIZE]>>,
    trace: Arc<dyn TraceSink>,
    now: VirtTime,
    cpu_cycles: u64,
    last_tb_tick: u64,
}

impl GossamerBoard {
    fn dec_wakeup_deadline(&self) -> Option<VirtTime> {
        let Cpu::Ppc32(core) = &self.cpu;
        let st = core.state();
        if (st.msr & msr::EE) == 0 {
            return None;
        }
        if st.dec_pending {
            return Some(self.now);
        }
        // MPC750 latches DEC exception on the 0 -> 0xFFFF_FFFF MSB transition (`MPC750UM §2.2`).
        let dec = st.dec;
        if (dec & 0x8000_0000) != 0 {
            return None;
        }
        let target_tb = self.last_tb_tick.saturating_add(u64::from(dec) + 1);
        Some(TIMEBASE_CLOCK.time_for_ticks(target_tb).max(self.now))
    }

    fn sync_timebase_and_devices(&mut self) {
        let tb_tick = TIMEBASE_CLOCK.ticks_at(self.now);
        if tb_tick > self.last_tb_tick {
            let delta = tb_tick - self.last_tb_tick;
            self.last_tb_tick = tb_tick;
            self.cpu.tick_timebase(delta);
        }
        self.cpu.set_now(self.now);
        self.irq.set_now(self.now);
        self.grackle.set_now(self.now);
        if self.grackle.is_tick_due(self.now)
            || (self.io_wake.load(Ordering::Acquire) && self.io_wake.swap(false, Ordering::AcqRel))
        {
            self.grackle.tick(self.now);
        }
    }
}

impl Snapshotable for GossamerBoard {
    fn snapshot_id(&self) -> &'static str {
        "boards.gossamer"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        // Bring lazily-synced PCI devices (such as VIA1/Cuda) to `self.now` before serializing.
        self.grackle.tick(self.now);
        writer.write_u64(self.now.as_nanos())?;
        writer.write_u64(self.cpu_cycles)?;
        writer.write_u64(self.last_tb_tick)?;
        writer.write_u32(self.cpu.snapshot_version())?;
        self.cpu.save_state(writer)?;
        writer.write_u32(self.ram.snapshot_version())?;
        self.ram.save_state(writer)?;
        writer.write_u32(self.bus.snapshot_version())?;
        self.bus.save_state(writer)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.now = VirtTime::from_nanos(reader.read_u64()?);
        self.cpu.set_now(self.now);
        self.irq.set_now(self.now);
        self.grackle.set_now(self.now);
        self.cpu_cycles = reader.read_u64()?;
        self.last_tb_tick = reader.read_u64()?;
        let cpu_ver = reader.read_u32()?;
        self.cpu.load_state(cpu_ver, reader)?;
        let ram_ver = reader.read_u32()?;
        self.ram.load_state_shared(ram_ver, reader)?;
        let bus_ver = reader.read_u32()?;
        self.bus.load_state(bus_ver, reader)?;
        self.grackle.tick(self.now);
        self.power.clear();
        Ok(())
    }
}

impl Machine for GossamerBoard {
    fn machine_id(&self) -> MachineId {
        GOSSAMER_ID
    }

    fn now(&self) -> VirtTime {
        self.now
    }

    fn next_wakeup(&self) -> Option<VirtTime> {
        if self.io_wake.load(Ordering::Acquire) {
            return Some(self.now);
        }
        let dec = self.dec_wakeup_deadline();
        let pci = self.grackle.next_deadline(self.now);
        match (dec, pci) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
    }

    fn cpu_ids(&self) -> Vec<CpuId> {
        vec![CpuId(0)]
    }

    fn cpu(&self, id: CpuId) -> Option<&Cpu> {
        (id == CpuId(0)).then_some(&self.cpu)
    }

    fn cpu_mut(&mut self, id: CpuId) -> Option<&mut Cpu> {
        (id == CpuId(0)).then_some(&mut self.cpu)
    }

    fn cpu_and_bus_mut(&mut self, id: CpuId) -> Option<(&Cpu, &mut AddressSpace)> {
        (id == CpuId(0)).then_some((&self.cpu, &mut self.bus))
    }

    fn step_one(&mut self) -> StepOutcome {
        let status = self.cpu.step(&mut self.bus, &*self.irq);
        let step_cycles = match status {
            StepStatus::Retired { cycles } => u64::from(cycles.max(1)),
            StepStatus::Idle => 1,
            StepStatus::Checkstop => 0,
        };
        if step_cycles > 0 {
            self.cpu_cycles = self.cpu_cycles.saturating_add(step_cycles);
            let target = cpu_cycles_to_ns(self.cpu_cycles);
            if target > self.now {
                self.now = target;
            }
            self.sync_timebase_and_devices();
        }
        let power = self.power.take();
        StepOutcome {
            cpu: CpuId(0),
            status,
            power,
        }
    }

    fn step_batch(&mut self, max_steps: u32) -> BatchOutcome {
        if max_steps == 0 {
            return BatchOutcome {
                cpu: CpuId(0),
                steps_retired: 0,
                cycles_retired: 0,
                last_status: StepStatus::Idle,
                power: None,
            };
        }

        // Drain asynchronous host I/O notifications once at batch entry.
        if self.io_wake.load(Ordering::Acquire) && self.io_wake.swap(false, Ordering::AcqRel) {
            self.irq.set_now(self.now);
            self.grackle.set_now(self.now);
            self.grackle.tick(self.now);
        }

        let mut next_event_cycle = deadline_ns_to_cpu_cycles(self.grackle.next_deadline_ns());
        if self.grackle.is_tick_due(self.now) {
            self.irq.set_now(self.now);
            self.grackle.tick(self.now);
            next_event_cycle = deadline_ns_to_cpu_cycles(self.grackle.next_deadline_ns());
        }

        let mut steps_retired = 0u32;
        let mut cycles_retired = 0u64;
        let mut last_status = StepStatus::Idle;
        let mut remaining = max_steps;

        let Cpu::Ppc32(core) = &mut self.cpu;
        let ram_len = self.ram.len() as u64;
        let mut gbus = GossamerBus {
            ram: &self.ram,
            ram_len,
            rom: &self.rom,
            bus: &mut self.bus,
            grackle: &self.grackle,
            irq: &self.irq,
            now: self.now,
            cpu_cycles: self.cpu_cycles,
            mmio_touched: false,
        };

        while remaining > 0 {
            let cycles_to_event = next_event_cycle.saturating_sub(gbus.cpu_cycles).max(1);
            let chunk = u64::from(remaining).min(cycles_to_event) as u32;

            let mut stop_batch = false;
            for _ in 0..chunk {
                let pre_now = gbus.now.max(cpu_cycles_to_ns(gbus.cpu_cycles));
                core.set_now(pre_now);

                let status = core.step(&mut gbus, &*self.irq);
                last_status = status;

                let step_cycles = match status {
                    StepStatus::Retired { cycles } => {
                        steps_retired = steps_retired.saturating_add(1);
                        cycles_retired = cycles_retired.saturating_add(u64::from(cycles));
                        u64::from(cycles.max(1))
                    }
                    StepStatus::Idle => {
                        stop_batch = true;
                        1
                    }
                    StepStatus::Checkstop => {
                        stop_batch = true;
                        0
                    }
                };

                if step_cycles > 0 {
                    gbus.cpu_cycles = gbus.cpu_cycles.saturating_add(step_cycles);
                    let tb_tick = gbus.cpu_cycles >> 4;
                    if tb_tick > self.last_tb_tick {
                        let delta = tb_tick - self.last_tb_tick;
                        self.last_tb_tick = tb_tick;
                        core.tick_timebase(delta);
                    }
                }

                remaining -= 1;

                if stop_batch || gbus.mmio_touched || gbus.cpu_cycles >= next_event_cycle {
                    break;
                }
            }

            let target = cpu_cycles_to_ns(gbus.cpu_cycles);
            if target > gbus.now {
                gbus.now = target;
            }

            if gbus.mmio_touched || stop_batch || gbus.cpu_cycles >= next_event_cycle {
                gbus.mmio_touched = false;
                let now = gbus.now;
                core.set_now(now);
                self.irq.set_now(now);
                self.grackle.set_now(now);
                if self.grackle.is_tick_due(now) {
                    self.grackle.tick(now);
                }
                if let Some(power) = self.power.take() {
                    self.now = gbus.now;
                    self.cpu_cycles = gbus.cpu_cycles;
                    return BatchOutcome {
                        cpu: CpuId(0),
                        steps_retired,
                        cycles_retired,
                        last_status,
                        power: Some(power),
                    };
                }
                if stop_batch {
                    break;
                }
                next_event_cycle = deadline_ns_to_cpu_cycles(self.grackle.next_deadline_ns());
            }
        }

        self.now = gbus.now;
        self.cpu_cycles = gbus.cpu_cycles;
        let now = self.now;
        core.set_now(now);
        self.irq.set_now(now);
        self.grackle.set_now(now);

        BatchOutcome {
            cpu: CpuId(0),
            steps_retired,
            cycles_retired,
            last_status,
            power: self.power.take(),
        }
    }

    fn advance_idle(&mut self, target: VirtTime) {
        if target <= self.now {
            return;
        }
        self.now = target;
        self.cpu_cycles = CPU_CLOCK.ticks_at(self.now);
        self.sync_timebase_and_devices();
    }

    fn reset(&mut self, hard: bool) {
        self.power.clear();
        if self
            .trace
            .is_enabled(TraceSubsystem::MACHINE, TraceLevel::Info)
        {
            self.trace.record(
                self.now,
                None,
                TraceSubsystem::MACHINE,
                TraceLevel::Info,
                TraceKind::Text(format!(
                    "Gossamer {} reset",
                    if hard { "hard" } else { "soft" }
                )),
            );
        }
        if hard {
            self.now = VirtTime::ZERO;
            self.cpu_cycles = 0;
            self.last_tb_tick = 0;
            self.cpu.set_now(VirtTime::ZERO);
            self.irq.set_now(VirtTime::ZERO);
            self.cpu.hard_reset();
            self.bus.reset_devices(true);
        } else {
            self.cpu.soft_reset();
        }
    }

    fn inject_input(&mut self, event: HostInputEvent) {
        if self.adb_bus.lock().unwrap().inject_input(event) {
            self.cpu.set_now(self.now);
            self.irq.set_now(self.now);
            self.grackle.set_now(self.now);
            self.grackle.tick(self.now);
        }
    }

    fn export_nvram(&self) -> Option<Vec<u8>> {
        Some(self.nvram.lock().unwrap().data().to_vec())
    }

    fn export_pram(&self) -> Option<Vec<u8>> {
        Some(self.pram.lock().unwrap().to_vec())
    }

    fn insert_media(
        &mut self,
        slot_id: &str,
        backend: Box<dyn BlockBackend>,
    ) -> Result<(), String> {
        if let Some((bus_id, dev_id)) = decode_ide_slot(slot_id) {
            return self.ide_channels[bus_id]
                .lock()
                .unwrap()
                .insert_media(dev_id, backend)
                .map_err(str::to_string);
        }
        if let Some(scsi_id) = decode_scsi_slot(slot_id) {
            let mut mesh = self.mesh.lock().unwrap();
            return match mesh.bus_mut().target_mut(scsi_id as u8) {
                Some(ScsiDevice::Cdrom(cd)) => {
                    cd.insert_media(backend);
                    Ok(())
                }
                Some(ScsiDevice::Disk(_)) => Err(format!(
                    "SCSI target '{slot_id}' is a fixed disk and does not support media insertion"
                )),
                None => Err(format!("no SCSI device attached to '{slot_id}'")),
            };
        }
        if slot_id == GOSSAMER_FLOPPY_SLOT {
            self.swim3.lock().unwrap().insert_media(backend, self.now);
            self.has_removable_drive = true;
            return Ok(());
        }
        Err(format!("unknown storage slot '{slot_id}'"))
    }

    fn eject_media(&mut self, slot_id: &str) -> Result<(), String> {
        if let Some((bus_id, dev_id)) = decode_ide_slot(slot_id) {
            return self.ide_channels[bus_id]
                .lock()
                .unwrap()
                .eject_media(dev_id)
                .map_err(str::to_string);
        }
        if let Some(scsi_id) = decode_scsi_slot(slot_id) {
            let mut mesh = self.mesh.lock().unwrap();
            return match mesh.bus_mut().target_mut(scsi_id as u8) {
                Some(ScsiDevice::Cdrom(cd)) => {
                    cd.eject_media();
                    Ok(())
                }
                Some(ScsiDevice::Disk(_)) => Err(format!(
                    "SCSI target '{slot_id}' is a fixed disk and does not support media ejection"
                )),
                None => Err(format!("no SCSI device attached to '{slot_id}'")),
            };
        }
        if slot_id == GOSSAMER_FLOPPY_SLOT {
            self.swim3.lock().unwrap().eject_media(self.now);
            return Ok(());
        }
        Err(format!("unknown storage slot '{slot_id}'"))
    }

    fn take_guest_ejected_slots(&mut self) -> Vec<String> {
        if !self.has_removable_drive {
            return Vec::new();
        }
        let mut ejected = Vec::new();
        for (bus_id, ch) in self.ide_channels.iter().enumerate() {
            let mut guard = ch.lock().unwrap();
            for (dev_id, &slot_id) in IDE_SLOT_IDS[bus_id].iter().enumerate() {
                if guard.take_guest_ejected(dev_id) {
                    ejected.push(slot_id.to_string());
                }
            }
        }
        {
            let mut mesh = self.mesh.lock().unwrap();
            for (scsi_id, &slot_id) in SCSI_SLOT_IDS.iter().enumerate() {
                if let Some(ScsiDevice::Cdrom(cd)) = mesh.bus_mut().target_mut(scsi_id as u8)
                    && cd.take_guest_ejected()
                {
                    ejected.push(slot_id.to_string());
                }
            }
        }
        if self.swim3.lock().unwrap().take_guest_ejected() {
            ejected.push(GOSSAMER_FLOPPY_SLOT.to_string());
        }
        ejected
    }

    fn hdd_io_ops(&self) -> u64 {
        let ide_hdd = self
            .ide_channels
            .iter()
            .map(|ch| ch.lock().unwrap().hdd_io_ops())
            .fold(0u64, u64::saturating_add);
        let scsi_hdd = self.mesh.lock().unwrap().bus().hdd_io_ops();
        ide_hdd.saturating_add(scsi_hdd)
    }

    fn cd_io_ops(&self) -> u64 {
        let ide_cd = self
            .ide_channels
            .iter()
            .map(|ch| ch.lock().unwrap().cd_io_ops())
            .fold(0u64, u64::saturating_add);
        let scsi_cd = self.mesh.lock().unwrap().bus().cd_io_ops();
        ide_cd.saturating_add(scsi_cd)
    }

    fn fdd_io_ops(&self) -> u64 {
        self.swim3.lock().unwrap().io_ops()
    }

    fn replace_net_backend(
        &mut self,
        slot_id: &str,
        backend: Box<dyn NetBackend>,
    ) -> Result<(), String> {
        if slot_id != GOSSAMER_ETH_SLOT {
            return Err(format!("unknown network slot '{slot_id}'"));
        }
        self.bmac.lock().unwrap().replace_backend(backend);
        Ok(())
    }

    fn net_io_ops(&self) -> u64 {
        self.bmac.lock().unwrap().io_ops()
    }
}

/// [`MachineBuilder`] constructing [`GossamerBoard`] instances from validated [`MachineSpec`]s.
pub struct GossamerBuilder;

impl MachineBuilder for GossamerBuilder {
    fn descriptor(&self) -> &'static MachineDescriptor {
        &GOSSAMER_DESCRIPTOR
    }

    fn build(
        &self,
        spec: &MachineSpec,
        mut resources: BuildResources,
    ) -> Result<Box<dyn Machine>, BuildError> {
        let mut ide0_drives: [Option<IdeDevice>; 2] = [None, None];
        let mut ide1_drives: [Option<IdeDevice>; 2] = [None, None];
        let mut scsi_targets: [Option<ScsiDevice>; SCSI_MAX_TARGETS] =
            std::array::from_fn(|_| None);
        let mut floppy_media: Option<Box<dyn BlockBackend>> = None;
        let mut has_removable_drive = false;
        let mut vram_size = RageProVramSize::Mib6;
        let mut monitor = MonitorPreset::DdcMultisync;

        for attach in &spec.slots {
            if attach.slot_id == ONBOARD_VIDEO_SLOT {
                if attach.device_id != ATI_RAGE_PRO_ID.0 {
                    return Err(BuildError::InvalidResource(format!(
                        "unsupported onboard video device '{}'",
                        attach.device_id
                    )));
                }
                if let Some(vram_val) = attach.params.get("vram_mib") {
                    let mib = match vram_val {
                        ParamValue::String(s) => s.parse::<usize>().ok(),
                        ParamValue::Int(n) => usize::try_from(*n).ok(),
                        ParamValue::Bool(_) => None,
                    };
                    vram_size = mib.and_then(RageProVramSize::from_mib).ok_or_else(|| {
                        BuildError::InvalidResource(format!(
                            "unsupported ATI Rage Pro VRAM size in slot '{}'",
                            attach.slot_id
                        ))
                    })?;
                }
                if let Some(mon_val) = attach.params.get("monitor") {
                    let parsed = match mon_val {
                        ParamValue::String(id) => MonitorPreset::from_id(id),
                        _ => None,
                    };
                    monitor = parsed.ok_or_else(|| {
                        BuildError::InvalidResource(format!(
                            "unsupported monitor preset in slot '{}'",
                            attach.slot_id
                        ))
                    })?;
                }
                continue;
            }
            if attach.slot_id == GOSSAMER_FLOPPY_SLOT {
                if attach.device_id != FLOPPY_DRIVE_ID.0 {
                    return Err(BuildError::InvalidResource(format!(
                        "unsupported floppy device '{}' in slot '{}'",
                        attach.device_id, attach.slot_id
                    )));
                }
                has_removable_drive = true;
                floppy_media = resources.block_backends.remove(&attach.slot_id);
                continue;
            }
            if let Some(scsi_id) = decode_scsi_slot(&attach.slot_id) {
                let device = if attach.device_id == SCSI_DISK_ID.0 {
                    let backend = resources
                        .block_backends
                        .remove(&attach.slot_id)
                        .ok_or_else(|| {
                            BuildError::InvalidResource(format!(
                                "missing block backend for SCSI disk in slot '{}'",
                                attach.slot_id
                            ))
                        })?;
                    ScsiDevice::Disk(ScsiDisk::new(backend))
                } else if attach.device_id == SCSI_CDROM_ID.0 {
                    has_removable_drive = true;
                    let backend = resources.block_backends.remove(&attach.slot_id);
                    ScsiDevice::Cdrom(ScsiCdrom::new(backend))
                } else {
                    return Err(BuildError::InvalidResource(format!(
                        "unsupported SCSI device '{}' in slot '{}'",
                        attach.device_id, attach.slot_id
                    )));
                };
                scsi_targets[scsi_id] = Some(device);
                continue;
            }
            let Some((bus_id, dev_id)) = decode_ide_slot(&attach.slot_id) else {
                return Err(BuildError::InvalidResource(format!(
                    "expansion slot '{}' is not yet wired on apple.gossamer-rev-bc",
                    attach.slot_id
                )));
            };
            let device = if attach.device_id == ATA_DISK_ID.0 {
                let backend = resources
                    .block_backends
                    .remove(&attach.slot_id)
                    .ok_or_else(|| {
                        BuildError::InvalidResource(format!(
                            "missing block backend for ATA disk in slot '{}'",
                            attach.slot_id
                        ))
                    })?;
                IdeDevice::Disk(AtaDisk::new(backend))
            } else if attach.device_id == ATAPI_CDROM_ID.0 {
                has_removable_drive = true;
                let backend = resources.block_backends.remove(&attach.slot_id);
                IdeDevice::Cdrom(AtapiCdrom::new(backend))
            } else {
                return Err(BuildError::InvalidResource(format!(
                    "unsupported IDE device '{}' in slot '{}'",
                    attach.device_id, attach.slot_id
                )));
            };
            if bus_id == 0 {
                ide0_drives[dev_id] = Some(device);
            } else {
                ide1_drives[dev_id] = Some(device);
            }
        }

        let rom = resources
            .rom
            .take()
            .ok_or(BuildError::MissingResource("rom"))?;
        if rom.len() != GOSSAMER_ROM_SIZE {
            return Err(BuildError::InvalidResource(format!(
                "expected {GOSSAMER_ROM_SIZE}-byte Gossamer ROM, got {} bytes",
                rom.len()
            )));
        }

        let total_ram_mib = spec.total_memory_mib();
        let total_ram_bytes = (total_ram_mib as usize)
            .checked_mul(1024 * 1024)
            .ok_or_else(|| BuildError::InvalidResource("RAM capacity overflow".to_string()))?;

        let trace: Arc<dyn TraceSink> = resources
            .trace
            .take()
            .unwrap_or_else(|| Arc::new(NullTrace));

        let ram = Arc::new(GuestMemory::new(total_ram_bytes));
        let irq = Arc::new(HeathrowIrq::new());
        irq.attach_trace(Arc::clone(&trace));
        let power = Arc::new(PowerControl::new());

        let io_wake = Arc::new(AtomicBool::new(false));
        let mut serial_a: Box<dyn SerialBackend> = resources
            .serial_ports
            .remove(&0)
            .unwrap_or_else(|| Box::new(NullSerial));
        let mut serial_b: Box<dyn SerialBackend> = resources
            .serial_ports
            .remove(&1)
            .unwrap_or_else(|| Box::new(NullSerial));
        serial_a.set_rx_notify(Arc::clone(&io_wake));
        serial_b.set_rx_notify(Arc::clone(&io_wake));
        let power_sink: Arc<dyn PowerSink> = power.clone();

        let mut i2c_bus = I2cBus::new();
        for (slot, &dimm_mib) in spec.dimm_mib.iter().enumerate() {
            if dimm_mib == 0 {
                continue;
            }
            let spd = SdramSpdEeprom::for_pc100_dimm(dimm_mib).ok_or_else(|| {
                BuildError::InvalidResource(format!(
                    "unsupported SDRAM DIMM size {dimm_mib} MiB in slot {slot}"
                ))
            })?;
            let addr7 = DIMM_SPD_BASE_ADDR7 + slot as u8;
            assert!(
                i2c_bus.attach(addr7, Box::new(spd)),
                "Gossamer DIMM SPD I2C address 0x{addr7:02x} must be unique"
            );
        }
        assert!(
            i2c_bus.attach(TDA7433_ADDR7, Box::new(Tda7433::new())),
            "Gossamer TDA7433 I2C address 0x{TDA7433_ADDR7:02x} must be unique"
        );

        let mut adb = AdbBus::new();
        adb.attach(Box::new(AdbKeyboard::new()));
        adb.attach(Box::new(AdbMouse::new()));
        let adb_bus = Arc::new(Mutex::new(adb));

        let net_backend: Box<dyn NetBackend> = resources
            .net_backends
            .remove(GOSSAMER_ETH_SLOT)
            .unwrap_or_else(|| Box::new(NullNet));
        let mac_address = resources
            .net_mac_addresses
            .remove(GOSSAMER_ETH_SLOT)
            .unwrap_or(DEFAULT_MAC_ADDRESS);

        let heathrow = Heathrow::new(HeathrowConfig {
            irq: Arc::clone(&irq),
            dma: Some(Arc::clone(&ram) as Arc<dyn DmaBus>),
            serial_a,
            serial_b,
            power_sink: Some(power_sink),
            initial_rtc_mac_secs: resources
                .initial_rtc_mac_secs
                .unwrap_or(DEFAULT_RTC_MAC_SECS),
            initial_nvram: resources.nvram.take(),
            initial_pram: resources.pram.take(),
            i2c_bus,
            adb_bus: Arc::clone(&adb_bus),
            ide0_drives,
            ide1_drives,
            scsi_targets,
            floppy_media,
            audio_sink: resources.audio.take(),
            net_backend,
            mac_address,
            trace: Arc::clone(&trace),
        });
        let ide_channels = [
            heathrow.ide_channel(0).expect("Heathrow IDE0"),
            heathrow.ide_channel(1).expect("Heathrow IDE1"),
        ];
        let mesh = heathrow.mesh_handle();
        let swim3 = heathrow.swim3_handle();
        let bmac = heathrow.bmac_handle();
        bmac.lock().unwrap().set_rx_notify(Arc::clone(&io_wake));
        let nvram = heathrow.nvram_handle();
        let pram = heathrow.pram_handle();

        let display = resources
            .display
            .take()
            .unwrap_or_else(|| Arc::new(NullDisplay));
        let ati_gpu = AtiRagePro::new(AtiRageProConfig {
            vram_size,
            monitor,
            irq_sink: Some(Arc::clone(&irq) as Arc<dyn rustyppc_core::irq::IrqSink>),
            irq_id: line::ATI_VIDEO,
            display,
            trace: Arc::clone(&trace),
            ..AtiRageProConfig::default()
        });

        let grackle = Grackle::new(DEFAULT_REVISION_ID);
        grackle.set_trace(Arc::clone(&trace));
        assert!(
            grackle.attach_device(HEATHROW_PCI_ADDR, Box::new(heathrow)),
            "Heathrow PCI slot 00:10.0 must be free"
        );
        assert!(
            grackle.attach_device(ATI_RAGE_PRO_PCI_ADDR, Box::new(ati_gpu)),
            "Onboard ATI 3D RAGE PRO PCI slot 00:12.0 must be free"
        );

        let mut bus = AddressSpace::new();

        // Priority -10: Grackle 60x bus fallback for unpopulated RAM / reserved holes (`MPC106UM §3.2`).
        let full_32bit = AddrRange::new(0, 1u64 << 32).expect("valid 4 GiB 32-bit physical space");
        bus.map_mmio(full_32bit, -10, Box::new(grackle.unmapped_window()));

        // Priority 10: Installed SDRAM (`0x0000_0000..total_ram_bytes`).
        let ram_range = AddrRange::new(0, total_ram_bytes as u64).expect("valid RAM range");
        bus.map_ram(ram_range, 10, Arc::clone(&ram), 0);

        // Priority 10: MPC106 Grackle Address Map B windows (`MPC106UM Table 3-4`).
        bus.map_mmio(pci_mem_range(), 10, Box::new(grackle.pci_mem_window()));
        bus.map_mmio(
            pci_low_mem_range(),
            10,
            Box::new(grackle.pci_low_mem_window()),
        );
        bus.map_mmio(pci_io_range(), 10, Box::new(grackle.pci_io_window()));
        bus.map_mmio(
            config_addr_range(),
            10,
            Box::new(grackle.config_addr_window()),
        );
        bus.map_mmio(
            config_data_range(),
            10,
            Box::new(grackle.config_data_window()),
        );

        // Priority 20: Gossamer motherboard configuration / personality ID register (`0xFF00_0004`).
        bus.map_mmio(
            AddrRange::new(BOARD_ID_BASE, BOARD_ID_SIZE).expect("valid board ID range"),
            20,
            Box::new(GossamerBoardId {
                id: GOSSAMER_BOARD_ID,
            }),
        );

        // Priority 20: 4 MiB Old World ROM at `0xFFC0_0000` plus 8 MiB `RCS0#` low-half mirror.
        let rom_len_u64 = GOSSAMER_ROM_SIZE as u64;
        bus.map_rom(
            AddrRange::new(ROM_MIRROR_BASE, rom_len_u64).expect("valid ROM mirror range"),
            20,
            Arc::clone(&rom),
            false,
        );
        bus.map_rom(
            AddrRange::new(ROM_MAIN_BASE, rom_len_u64).expect("valid ROM main range"),
            20,
            Arc::clone(&rom),
            false,
        );

        let hid1_pll = mpc750::hid1_from_pll_cfg(GOSSAMER_PLL_4X);
        let mut cpu = Cpu::ppc32(Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, hid1_pll));
        cpu.set_trace(Arc::clone(&trace));

        if trace.is_enabled(TraceSubsystem::MACHINE, TraceLevel::Info) {
            trace.record(
                VirtTime::ZERO,
                None,
                TraceSubsystem::MACHINE,
                TraceLevel::Info,
                TraceKind::Text(format!(
                    "Gossamer board assembled: MPC750 @ 266.67 MHz, {total_ram_mib} MiB SDRAM, {} MiB ATI Rage Pro ({})",
                    vram_size as usize,
                    monitor.label()
                )),
            );
        }

        let board = GossamerBoard {
            cpu,
            ram,
            rom,
            bus,
            grackle,
            irq,
            power,
            io_wake,
            adb_bus,
            ide_channels,
            mesh,
            swim3,
            has_removable_drive,
            bmac,
            nvram,
            pram,
            trace,
            now: VirtTime::ZERO,
            cpu_cycles: 0,
            last_tb_tick: 0,
        };
        board.grackle.tick(VirtTime::ZERO);
        Ok(Box::new(board))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_allowed_gossamer_dimm_size_has_a_valid_spd_profile() {
        for &size_mib in GOSSAMER_DESCRIPTOR.memory.allowed_dimm_mib {
            if size_mib == 0 {
                continue;
            }
            assert!(
                SdramSpdEeprom::for_pc100_dimm(size_mib).is_some(),
                "missing PC100 SPD profile for allowed DIMM size {size_mib} MiB"
            );
        }
    }

    #[test]
    fn fast_clock_math_matches_clock_domain_and_deadline_boundaries() {
        for cycles in 0..4096u64 {
            assert_eq!(cpu_cycles_to_ns(cycles), CPU_CLOCK.time_for_ticks(cycles));
        }
        for cycles in [1_000_000u64, 1_000_000_000, 100_000_000_000] {
            assert_eq!(cpu_cycles_to_ns(cycles), CPU_CLOCK.time_for_ticks(cycles));
        }
        for deadline_ns in 1..4096u64 {
            let c = deadline_ns_to_cpu_cycles(deadline_ns);
            assert!(cpu_cycles_to_ns(c).as_nanos() >= deadline_ns);
            assert!(cpu_cycles_to_ns(c - 1).as_nanos() < deadline_ns);
        }
        assert_eq!(deadline_ns_to_cpu_cycles(0), 0);
        assert_eq!(deadline_ns_to_cpu_cycles(u64::MAX), u64::MAX);
    }

    #[test]
    fn step_batch_is_bit_identical_to_step_one_across_ram_rom_tb_and_mmio() {
        let mut rom_bytes = vec![0u8; GOSSAMER_ROM_SIZE];
        // Synthetic reset vector at 0xFFF0_0100 (offset 0x0030_0100 inside 4 MiB ROM):
        //   0x00: lis   r3, 0xFF00       ; Board ID MMIO base
        //   0x04: lhz   r4, 4(r3)        ; MMIO read -> 0xB00C
        //   0x08: li    r5, 0x1000       ; RAM cursor
        //   0x0C: li    r6, 200          ; loop counter
        //   0x10: mtctr r6
        //   loop (0x14):
        //   0x14: mftb  r7               ; read TBL (depends on exact 16:1 TB cadence)
        //   0x18: add   r4, r4, r7
        //   0x1C: stwu  r4, 4(r5)        ; RAM store
        //   0x20: lwz   r8, 0(r5)        ; RAM load
        //   0x24: add   r4, r4, r8
        //   0x28: bdnz  -20              ; branch back to 0x14
        //   0x2C: b     0                ; spin forever
        let enc_spr = |spr_num: u16| -> u32 {
            let lo = u32::from(spr_num & 0x1F);
            let hi = u32::from((spr_num >> 5) & 0x1F);
            (lo << 5) | hi
        };
        let prog: [u32; 12] = [
            (15 << 26) | (3 << 21) | 0xFF00,
            (40 << 26) | (4 << 21) | (3 << 16) | 4,
            (14 << 26) | (5 << 21) | 0x1000,
            (14 << 26) | (6 << 21) | 200,
            (31 << 26) | (6 << 21) | (enc_spr(9) << 11) | (467 << 1),
            (31 << 26) | (7 << 21) | (enc_spr(268) << 11) | (371 << 1),
            (31 << 26) | (4 << 21) | (4 << 16) | (7 << 11) | (266 << 1),
            (37 << 26) | (4 << 21) | (5 << 16) | 4,
            (32 << 26) | (8 << 21) | (5 << 16),
            (31 << 26) | (4 << 21) | (4 << 16) | (8 << 11) | (266 << 1),
            (16 << 26) | (16 << 21) | ((-20i16 as u16 as u32) & 0xFFFC),
            (18 << 26),
        ];
        let base = 0x0030_0100usize;
        for (i, word) in prog.iter().enumerate() {
            rom_bytes[base + i * 4..base + i * 4 + 4].copy_from_slice(&word.to_be_bytes());
        }
        let rom: Arc<[u8]> = Arc::from(rom_bytes);

        let mut spec = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
        spec.dimm_mib = vec![32];

        let mut m_single = GossamerBuilder
            .build(&spec, BuildResources::with_rom(Arc::clone(&rom)))
            .unwrap();
        let mut m_batch = GossamerBuilder
            .build(&spec, BuildResources::with_rom(rom))
            .unwrap();

        let total_steps = 1500u32;
        for _ in 0..total_steps {
            let out = m_single.step_one();
            assert!(matches!(out.status, StepStatus::Retired { .. }));
        }
        let mut remaining = total_steps;
        while remaining > 0 {
            let batch = m_batch.step_batch(remaining.min(384));
            assert!(matches!(batch.last_status, StepStatus::Retired { .. }));
            remaining -= batch.steps_retired;
        }

        assert_eq!(m_single.now(), m_batch.now());
        let Cpu::Ppc32(c1) = m_single.cpu(CpuId(0)).unwrap();
        let Cpu::Ppc32(c2) = m_batch.cpu(CpuId(0)).unwrap();
        assert_eq!(c1.state().pc, c2.state().pc);
        assert_eq!(c1.state().gpr, c2.state().gpr);
        assert_eq!(c1.state().cr, c2.state().cr);
        assert_eq!(c1.state().ctr, c2.state().ctr);
        assert_eq!(c1.state().tb, c2.state().tb);
        assert_eq!(c1.state().dec, c2.state().dec);
        assert_eq!(c1.state().cycles, c2.state().cycles);
    }

    #[test]
    fn onboard_video_slot_validates_and_configures_vram_and_monitor() {
        use crate::catalog::device::DeviceCatalog;
        use crate::catalog::register_default_devices;
        use crate::machine::MachineFactory;
        use crate::spec::SlotAttachment;
        use crate::validate::validate_spec;

        let mut devices = DeviceCatalog::new();
        register_default_devices(&mut devices);
        let mut factory = MachineFactory::new();
        crate::boards::register_default_boards(&mut factory);

        let mut spec = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
        spec.dimm_mib = vec![128];
        spec.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);
        spec.slots.push(
            SlotAttachment::new(ONBOARD_VIDEO_SLOT, ATI_RAGE_PRO_ID.0)
                .with_param("vram_mib", ParamValue::String("4".to_owned()))
                .with_param("monitor", ParamValue::String("apple-ms17".to_owned())),
        );
        assert!(validate_spec(&spec, factory.catalog(), &devices).is_ok());

        let rom: Arc<[u8]> = Arc::from(vec![0u8; GOSSAMER_ROM_SIZE]);
        let mut board = factory
            .build(&spec, &devices, BuildResources::with_rom(rom))
            .expect("build with 4 MiB VRAM + apple-ms17");

        // Program ATI BAR2 to 0x8000_0000 via Grackle CONFIG_ADDR/DATA and read MEM_CNTL[3:0] = 7 (4 MiB).
        let (_, bus) = board.cpu_and_bus_mut(CpuId(0)).unwrap();
        let cfg_addr = |reg: u32| -> u32 { 0x8000_0000 | (18 << 11) | (reg & 0xFC) };
        bus.write_u32(PhysAddr(0xFEC0_0000), cfg_addr(0x18).swap_bytes())
            .unwrap();
        bus.write_u32(PhysAddr(0xFEE0_0000), 0x8000_0000u32.swap_bytes())
            .unwrap();
        bus.write_u32(PhysAddr(0xFEC0_0000), cfg_addr(0x04).swap_bytes())
            .unwrap();
        bus.write_u32(PhysAddr(0xFEE0_0000), 0x0000_0002u32.swap_bytes())
            .unwrap();

        let mem_cntl_be = bus.read_u32(PhysAddr(0x8000_0400 + 0x2C * 4)).unwrap();
        assert_eq!(mem_cntl_be.swap_bytes() & 0x0F, 7); // 4 MiB SGRAM

        // Invalid VRAM size is rejected by catalog validation.
        let mut bad = spec.clone();
        bad.slots[0]
            .params
            .insert("vram_mib".to_owned(), ParamValue::String("16".to_owned()));
        assert!(validate_spec(&bad, factory.catalog(), &devices).is_err());
    }

    #[test]
    fn scsi_slots_validate_wire_and_hotswap_on_gossamer() {
        use crate::catalog::device::DeviceCatalog;
        use crate::catalog::register_default_devices;
        use crate::machine::MachineFactory;
        use crate::spec::SlotAttachment;
        use crate::validate::validate_spec;
        use rustyppc_devices::storage::MemoryBlock;

        let mut devices = DeviceCatalog::new();
        register_default_devices(&mut devices);
        let mut factory = MachineFactory::new();
        crate::boards::register_default_boards(&mut factory);

        let mut spec = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
        spec.dimm_mib = vec![128];
        spec.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);
        spec.slots.push(
            SlotAttachment::new("scsi-0", SCSI_DISK_ID.0)
                .with_param("image", ParamValue::String("scsi0.img".to_owned())),
        );
        spec.slots
            .push(SlotAttachment::new("scsi-3", SCSI_CDROM_ID.0));
        assert!(validate_spec(&spec, factory.catalog(), &devices).is_ok());

        let rom: Arc<[u8]> = Arc::from(vec![0u8; GOSSAMER_ROM_SIZE]);
        let resources = BuildResources::with_rom(rom)
            .with_block_backend("scsi-0", Box::new(MemoryBlock::new(4 * 512, 512, false)));
        let mut board = factory
            .build(&spec, &devices, resources)
            .expect("build with scsi-0 disk + scsi-3 empty cdrom");

        // Hot-swap SCSI CD-ROM media and reject media insertion on fixed SCSI disk.
        assert!(
            board
                .insert_media("scsi-3", Box::new(MemoryBlock::new(2048, 2048, true)))
                .is_ok()
        );
        assert!(board.eject_media("scsi-3").is_ok());
        assert!(
            board
                .insert_media("scsi-0", Box::new(MemoryBlock::new(512, 512, true)))
                .is_err()
        );
    }

    #[test]
    fn floppy_slot_validates_wires_and_hotswaps_on_gossamer() {
        use crate::catalog::device::DeviceCatalog;
        use crate::catalog::register_default_devices;
        use crate::machine::MachineFactory;
        use crate::spec::SlotAttachment;
        use crate::validate::validate_spec;
        use rustyppc_devices::storage::MemoryBlock;
        use rustyppc_devices::storage::swim3::{FLOPPY_HD_SIZE_BYTES, FLOPPY_SECTOR_SIZE};

        let mut devices = DeviceCatalog::new();
        register_default_devices(&mut devices);
        let mut factory = MachineFactory::new();
        crate::boards::register_default_boards(&mut factory);

        let mut spec = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
        spec.dimm_mib = vec![128];
        spec.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);
        spec.slots
            .push(SlotAttachment::new(GOSSAMER_FLOPPY_SLOT, FLOPPY_DRIVE_ID.0));
        assert!(validate_spec(&spec, factory.catalog(), &devices).is_ok());

        let rom: Arc<[u8]> = Arc::from(vec![0u8; GOSSAMER_ROM_SIZE]);
        let resources = BuildResources::with_rom(rom);
        let mut board = factory
            .build(&spec, &devices, resources)
            .expect("build with empty internal floppy drive");

        assert_eq!(board.fdd_io_ops(), 0);
        assert!(
            board
                .insert_media(
                    GOSSAMER_FLOPPY_SLOT,
                    Box::new(MemoryBlock::new(
                        FLOPPY_HD_SIZE_BYTES as usize,
                        FLOPPY_SECTOR_SIZE as u32,
                        false,
                    )),
                )
                .is_ok()
        );
        assert!(board.eject_media(GOSSAMER_FLOPPY_SLOT).is_ok());
    }
}
