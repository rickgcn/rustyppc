//! Power Macintosh G3 (Beige) — Gossamer Rev B/C board (`apple.gossamer-rev-bc`,
//! `G3DEVNOTE`, `MPC106UM Table 3-4`).
//!
//! Wires an `MPC750` processor (`233 / 266 / 300 / 333 MHz` selectable on a `66.67 MHz` 60x bus
//! and `16.67 MHz` timebase), `32..=768 MiB` SDRAM across 3 DIMM slots, a 4 MiB Old World system
//! ROM mapped at `0xFFC0_0000..0x1_0000_0000` (with 8 MiB `RCS0#` low-half mirror at
//! `0xFF80_0000..0xFFC0_0000`), an `MPC106` Grackle host bridge (Address Map B), an Apple
//! Heathrow Mac I/O ASIC at PCI `00:10.0` providing 64-line IRQ dispatch, `Z85C30` ESCC serial,
//! `VIA1` + Apple `Cuda` (`ADB`/RTC/PRAM/Power), and 8 KiB NVRAM, an onboard ATI 3D RAGE PRO
//! display controller at PCI `00:12.0` (`2 / 4 / 6 MiB` SGRAM, Heathrow `IRQ 22`), a `PERCH`
//! personality slot (`personality-0`), and three 32-bit PCI expansion slots (`pci-slot-a/b/c` at
//! `00:0D.0`/`IRQ 23`, `00:0E.0`/`IRQ 24`, and `00:0F.0`/`IRQ 25`).
//!
//! # Unimplemented Hardware Scope
//!
//! - **Built-in third-party PCI expansion cards**: All three 32-bit PCI slots (`pci-slot-a/b/c`)
//!   are routed to Grackle (`00:0D.0..=00:0F.0`) and Heathrow (`IRQ 23..=25`) and accept any
//!   [`rustyppc_devices::pci::PciDevice`] supplied via [`BuildResources::pci_devices`], while
//!   optional add-in PCI card implementations remain outside this board module.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use rustyppc_core::addr::{AddrRange, PhysAddr};
use rustyppc_core::bus::{BusFault, BusResult, DmaBus, MemoryBus, MmioDevice};
use rustyppc_core::endian::{self, AccessSize};
use rustyppc_core::irq::{CpuId, IrqId};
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
use rustyppc_devices::audio::davbus::DavBusCodec;
use rustyppc_devices::audio::screamer::ScreamerCodec;
use rustyppc_devices::bridge::grackle::{
    DEFAULT_REVISION_ID, Grackle, PCI_MEM_BASE, PCI_MEM_SIZE, config_addr_range, config_data_range,
    pci_io_range, pci_low_mem_range, pci_mem_range,
};
use rustyppc_devices::i2c::I2cBus;
use rustyppc_devices::i2c::perch::{PERCH_EEPROM_ADDR7, PerchEeprom};
use rustyppc_devices::i2c::spd::SdramSpdEeprom;
use rustyppc_devices::i2c::tda7433::{TDA7433_ADDR7, Tda7433};
use rustyppc_devices::input::HostInputEvent;
use rustyppc_devices::irq::heathrow::{HeathrowIrq, line};
use rustyppc_devices::macio::heathrow::{HEATHROW_PCI_ADDR, Heathrow, HeathrowConfig};
use rustyppc_devices::macio::nvram::HeathrowNvram;
use rustyppc_devices::net::bmac::{BMac, DEFAULT_MAC_ADDRESS};
use rustyppc_devices::net::{NetBackend, NullNet};
use rustyppc_devices::pci::PciAddress;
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
use rustyppc_jit::context::{GuestMemoryView, JitBus};
use rustyppc_jit::engine::Ppc32Jit;

use crate::catalog::device::{BusKind, DeviceCategory, ParamValue};
use crate::catalog::machine::{
    CpuClockOption, CpuTopology, MachineDescriptor, MachineFamily, MachineId, MemoryTopology,
    RomSpec, SlotDescriptor,
};
use crate::catalog::personality::{PERSONALITY_SLOT, WHISPER_AUDIO_CARD_ID};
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
use crate::spec::{CpuEngine, MachineSpec};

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

const CPU_CLOCK_233: ClockDomain = match ClockDomain::new(700_000_000, 3) {
    Some(c) => c,
    None => unreachable!(),
};
const CPU_CLOCK_266: ClockDomain = match ClockDomain::new(800_000_000, 3) {
    Some(c) => c,
    None => unreachable!(),
};
const CPU_CLOCK_300: ClockDomain = match ClockDomain::new(300_000_000, 1) {
    Some(c) => c,
    None => unreachable!(),
};
const CPU_CLOCK_333: ClockDomain = match ClockDomain::new(1_000_000_000, 3) {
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

/// Default nominal CPU clock speed in MHz for Gossamer Rev B/C.
pub const GOSSAMER_DEFAULT_CPU_MHZ: u32 = 266;

/// Supported `MPC750` core clock options on Gossamer Rev B/C (`66.67 MHz` 60x bus).
const GOSSAMER_CPU_CLOCKS: [CpuClockOption; 4] = [
    CpuClockOption {
        mhz: 233,
        label: "233 MHz",
        clock: CPU_CLOCK_233,
    },
    CpuClockOption {
        mhz: 266,
        label: "266 MHz",
        clock: CPU_CLOCK_266,
    },
    CpuClockOption {
        mhz: 300,
        label: "300 MHz",
        clock: CPU_CLOCK_300,
    },
    CpuClockOption {
        mhz: 333,
        label: "333 MHz",
        clock: CPU_CLOCK_333,
    },
];

/// Exact Gossamer Rev B/C CPU clock profile pairing `MPC750` `PLL_CFG[0:3]` with hot-path cycle math.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GossamerClock {
    /// 233.33 MHz (`3.5:1` ratio on `66.67 MHz` bus, `14` cycles / TB tick, `PLL_CFG = 0b1110`).
    Mhz233,
    /// 266.67 MHz (`4.0:1` ratio on `66.67 MHz` bus, `16` cycles / TB tick, `PLL_CFG = 0b1010`).
    Mhz266,
    /// 300.00 MHz (`4.5:1` ratio on `66.67 MHz` bus, `18` cycles / TB tick, `PLL_CFG = 0b0111`).
    Mhz300,
    /// 333.33 MHz (`5.0:1` ratio on `66.67 MHz` bus, `20` cycles / TB tick, `PLL_CFG = 0b1011`).
    Mhz333,
}

impl GossamerClock {
    const fn from_mhz(mhz: u32) -> Option<Self> {
        match mhz {
            233 => Some(Self::Mhz233),
            266 => Some(Self::Mhz266),
            300 => Some(Self::Mhz300),
            333 => Some(Self::Mhz333),
            _ => None,
        }
    }

    const fn pll_cfg(self) -> u8 {
        match self {
            Self::Mhz233 => 0b1110,
            Self::Mhz266 => 0b1010,
            Self::Mhz300 => 0b0111,
            Self::Mhz333 => 0b1011,
        }
    }

    const fn clock_domain(self) -> ClockDomain {
        match self {
            Self::Mhz233 => CPU_CLOCK_233,
            Self::Mhz266 => CPU_CLOCK_266,
            Self::Mhz300 => CPU_CLOCK_300,
            Self::Mhz333 => CPU_CLOCK_333,
        }
    }

    const fn display_mhz(self) -> &'static str {
        match self {
            Self::Mhz233 => "233.33 MHz",
            Self::Mhz266 => "266.67 MHz",
            Self::Mhz300 => "300.00 MHz",
            Self::Mhz333 => "333.33 MHz",
        }
    }

    /// Converts core cycles to exact ceiling nanoseconds matching `clock_domain().time_for_ticks`.
    #[inline(always)]
    const fn cycles_to_ns(self, cycles: u64) -> VirtTime {
        match self {
            Self::Mhz233 => {
                const FAST_LIMIT: u64 = u64::MAX / 30;
                if cycles <= FAST_LIMIT {
                    VirtTime::from_nanos((cycles * 30).div_ceil(7))
                } else {
                    CPU_CLOCK_233.time_for_ticks(cycles)
                }
            }
            Self::Mhz266 => {
                const FAST_LIMIT: u64 = (u64::MAX - 3) / 15;
                if cycles <= FAST_LIMIT {
                    VirtTime::from_nanos((cycles * 15 + 3) >> 2)
                } else {
                    CPU_CLOCK_266.time_for_ticks(cycles)
                }
            }
            Self::Mhz300 => {
                const FAST_LIMIT: u64 = u64::MAX / 10;
                if cycles <= FAST_LIMIT {
                    VirtTime::from_nanos((cycles * 10).div_ceil(3))
                } else {
                    CPU_CLOCK_300.time_for_ticks(cycles)
                }
            }
            Self::Mhz333 => {
                const FAST_LIMIT: u64 = u64::MAX / 3;
                if cycles <= FAST_LIMIT {
                    VirtTime::from_nanos(cycles * 3)
                } else {
                    CPU_CLOCK_333.time_for_ticks(cycles)
                }
            }
        }
    }

    /// Returns the earliest core cycle `c` for which `self.cycles_to_ns(c).as_nanos() >= deadline_ns`.
    #[inline]
    const fn deadline_ns_to_cycles(self, deadline_ns: u64) -> u64 {
        if deadline_ns == 0 {
            return 0;
        }
        if deadline_ns == u64::MAX {
            return u64::MAX;
        }
        let cycles = match self {
            Self::Mhz233 => ((deadline_ns as u128) * 7 + 23) / 30,
            Self::Mhz266 => ((deadline_ns as u128) * 4 + 11) / 15,
            Self::Mhz300 => ((deadline_ns as u128) * 3 + 7) / 10,
            Self::Mhz333 => (deadline_ns as u128).div_ceil(3),
        };
        if cycles > u64::MAX as u128 {
            u64::MAX
        } else {
            cycles as u64
        }
    }

    /// Converts cumulative core cycles to cumulative `16.67 MHz` Timebase ticks.
    #[inline(always)]
    const fn cycles_to_tb_ticks(self, cycles: u64) -> u64 {
        match self {
            Self::Mhz233 => cycles / 14,
            Self::Mhz266 => cycles >> 4,
            Self::Mhz300 => cycles / 18,
            Self::Mhz333 => cycles / 20,
        }
    }
}

/// Hardware PCI bus address and Heathrow interrupt line routing for Gossamer's 3 PCI slots.
pub const GOSSAMER_PCI_SLOT_ROUTES: [(&str, PciAddress, IrqId); 3] = [
    (
        "pci-slot-a",
        match PciAddress::new(0, 0x0D, 0) {
            Some(a) => a,
            None => unreachable!(),
        },
        line::PCI_SLOT_A,
    ),
    (
        "pci-slot-b",
        match PciAddress::new(0, 0x0E, 0) {
            Some(a) => a,
            None => unreachable!(),
        },
        line::PCI_SLOT_B,
    ),
    (
        "pci-slot-c",
        match PciAddress::new(0, 0x0F, 0) {
            Some(a) => a,
            None => unreachable!(),
        },
        line::PCI_SLOT_C,
    ),
];

/// Returns the Gossamer `(PciAddress, IrqId)` wiring for one of `pci-slot-a/b/c`.
pub fn gossamer_pci_slot_route(slot_id: &str) -> Option<(PciAddress, IrqId)> {
    GOSSAMER_PCI_SLOT_ROUTES
        .iter()
        .find(|&&(id, _, _)| id == slot_id)
        .map(|&(_, addr, irq)| (addr, irq))
}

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

const GOSSAMER_SLOTS: [SlotDescriptor; 17] = [
    SlotDescriptor {
        id: ONBOARD_VIDEO_SLOT,
        label: "Onboard Video",
        bus: BusKind::ONBOARD,
        allowed_categories: &[DeviceCategory::Video],
        required: false,
    },
    SlotDescriptor {
        id: PERSONALITY_SLOT,
        label: "Personality Card (PERCH)",
        bus: BusKind::PERSONALITY,
        allowed_categories: &[
            DeviceCategory::Audio,
            DeviceCategory::Video,
            DeviceCategory::Expansion,
        ],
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
        allowed_clocks: &GOSSAMER_CPU_CLOCKS,
        default_clock_mhz: GOSSAMER_DEFAULT_CPU_MHZ,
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
    clock: GossamerClock,
    now: VirtTime,
    cpu_cycles: u64,
    mmio_touched: bool,
}

impl GossamerBus<'_> {
    #[inline]
    fn sync_mmio_read_fallback(&mut self) {
        let target = self.clock.cycles_to_ns(self.cpu_cycles);
        if target > self.now {
            self.now = target;
        }
        self.irq.set_now(self.now);
        self.grackle.set_now(self.now);
        if self.grackle.is_tick_due(self.now) {
            self.mmio_touched = true;
        }
    }

    #[inline]
    fn sync_mmio_write(&mut self) {
        let target = self.clock.cycles_to_ns(self.cpu_cycles);
        if target > self.now {
            self.now = target;
        }
        self.irq.set_now(self.now);
        self.grackle.set_now(self.now);
        self.mmio_touched = true;
    }

    #[inline]
    fn read_pci_mem_direct(&mut self, pa: u32, size: AccessSize) -> BusResult<u64> {
        let target = self.clock.cycles_to_ns(self.cpu_cycles);
        if target > self.now {
            self.now = target;
        }
        let (val, dl_changed) = self.grackle.read_pci_mem_fast(pa, size, self.now)?;
        if dl_changed {
            self.mmio_touched = true;
        }
        Ok(val)
    }

    #[cold]
    #[inline(never)]
    fn read_u8_mmio(&mut self, addr: PhysAddr) -> BusResult<u8> {
        let pa = addr.raw();
        if (PCI_MEM_BASE..PCI_MEM_BASE + PCI_MEM_SIZE).contains(&pa) {
            return self
                .read_pci_mem_direct(pa as u32, AccessSize::U8)
                .map(|v| v as u8);
        }
        let prev_dl = self.grackle.next_deadline_ns();
        self.sync_mmio_read_fallback();
        let res = self.bus.read_u8(addr);
        if self.grackle.next_deadline_ns() != prev_dl {
            self.mmio_touched = true;
        }
        res
    }

    #[cold]
    #[inline(never)]
    fn read_u16_mmio(&mut self, addr: PhysAddr) -> BusResult<u16> {
        let pa = addr.raw();
        if pa >= PCI_MEM_BASE && pa + 2 <= PCI_MEM_BASE + PCI_MEM_SIZE {
            return self
                .read_pci_mem_direct(pa as u32, AccessSize::U16)
                .map(|v| v as u16);
        }
        let prev_dl = self.grackle.next_deadline_ns();
        self.sync_mmio_read_fallback();
        let res = self.bus.read_u16(addr);
        if self.grackle.next_deadline_ns() != prev_dl {
            self.mmio_touched = true;
        }
        res
    }

    #[cold]
    #[inline(never)]
    fn read_u32_mmio(&mut self, addr: PhysAddr) -> BusResult<u32> {
        let pa = addr.raw();
        if pa >= PCI_MEM_BASE && pa + 4 <= PCI_MEM_BASE + PCI_MEM_SIZE {
            return self
                .read_pci_mem_direct(pa as u32, AccessSize::U32)
                .map(|v| v as u32);
        }
        let prev_dl = self.grackle.next_deadline_ns();
        self.sync_mmio_read_fallback();
        let res = self.bus.read_u32(addr);
        if self.grackle.next_deadline_ns() != prev_dl {
            self.mmio_touched = true;
        }
        res
    }

    #[cold]
    #[inline(never)]
    fn read_u64_mmio(&mut self, addr: PhysAddr) -> BusResult<u64> {
        let pa = addr.raw();
        if pa >= PCI_MEM_BASE && pa + 8 <= PCI_MEM_BASE + PCI_MEM_SIZE {
            return self.read_pci_mem_direct(pa as u32, AccessSize::U64);
        }
        let prev_dl = self.grackle.next_deadline_ns();
        self.sync_mmio_read_fallback();
        let res = self.bus.read_u64(addr);
        if self.grackle.next_deadline_ns() != prev_dl {
            self.mmio_touched = true;
        }
        res
    }

    #[cold]
    #[inline(never)]
    fn write_u8_mmio(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
        self.sync_mmio_write();
        self.bus.write_u8(addr, val)
    }

    #[cold]
    #[inline(never)]
    fn write_u16_mmio(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
        self.sync_mmio_write();
        self.bus.write_u16(addr, val)
    }

    #[cold]
    #[inline(never)]
    fn write_u32_mmio(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
        self.sync_mmio_write();
        self.bus.write_u32(addr, val)
    }

    #[cold]
    #[inline(never)]
    fn write_u64_mmio(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
        self.sync_mmio_write();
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

impl JitBus for GossamerBus<'_> {
    #[inline]
    fn sync_jit_cycles(&mut self, pending_cycles: u64) {
        let target = self
            .clock
            .cycles_to_ns(self.cpu_cycles.saturating_add(pending_cycles));
        if target > self.now {
            self.now = target;
        }
    }

    #[inline]
    fn jit_mmio_touched(&self) -> bool {
        self.mmio_touched
    }

    #[inline]
    fn jit_timebase_clock(&self) -> Option<(u64, u64)> {
        let tb_div = match self.clock {
            GossamerClock::Mhz233 => 14,
            GossamerClock::Mhz266 => 16,
            GossamerClock::Mhz300 => 18,
            GossamerClock::Mhz333 => 20,
        };
        Some((self.cpu_cycles, tb_div))
    }
}

/// Executable Power Macintosh G3 (Beige) board instance.
pub struct GossamerBoard {
    cpu: Cpu,
    jit: Option<Ppc32Jit>,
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
    clock: GossamerClock,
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
        if let Some(ref mut jit) = self.jit {
            jit.flush_all();
        }
        let _ = self.ram.take_dma_dirty_pages();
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
            let target = self.clock.cycles_to_ns(self.cpu_cycles);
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

        let mut next_event_cycle = self
            .clock
            .deadline_ns_to_cycles(self.grackle.next_deadline_ns());
        if self.grackle.is_tick_due(self.now) {
            self.irq.set_now(self.now);
            self.grackle.tick(self.now);
            next_event_cycle = self
                .clock
                .deadline_ns_to_cycles(self.grackle.next_deadline_ns());
        }

        let mut steps_retired = 0u32;
        let mut cycles_retired = 0u64;
        let mut last_status = StepStatus::Idle;
        let mut remaining = max_steps;

        if let Some(ref mut jit) = self.jit
            && self.ram.has_dma_dirty()
        {
            for page in self.ram.take_dma_dirty_pages() {
                jit.invalidate_code_page(page as u32);
            }
        }

        let Cpu::Ppc32(core) = &mut self.cpu;
        let ram_len = self.ram.len() as u64;
        let clock = self.clock;
        let tb_div = match clock {
            GossamerClock::Mhz233 => 14u64,
            GossamerClock::Mhz266 => 16u64,
            GossamerClock::Mhz300 => 18u64,
            GossamerClock::Mhz333 => 20u64,
        };
        let mut gbus = GossamerBus {
            ram: &self.ram,
            ram_len,
            rom: &self.rom,
            bus: &mut self.bus,
            grackle: &self.grackle,
            irq: &self.irq,
            clock,
            now: self.now,
            cpu_cycles: self.cpu_cycles,
            mmio_touched: false,
        };

        while remaining > 0 {
            let cycles_to_event = next_event_cycle.saturating_sub(gbus.cpu_cycles).max(1);
            let chunk = u64::from(remaining).min(cycles_to_event) as u32;

            let mut stop_batch = false;
            if let Some(ref mut jit) = self.jit {
                let mut chunk_rem = chunk;
                let mem_view = GuestMemoryView {
                    ram: self.ram.raw_atomic_slice(),
                    rom: &self.rom,
                    rom_phys_base: ROM_MAIN_BASE as u32,
                };
                while chunk_rem > 0 {
                    let pre_now = gbus.now.max(clock.cycles_to_ns(gbus.cpu_cycles));
                    core.set_now(pre_now);

                    let cycles_to_dec = {
                        let st = core.state();
                        if (st.msr & msr::EE) != 0 && !st.dec_pending && (st.dec & 0x8000_0000) == 0
                        {
                            let target_tb = self.last_tb_tick.saturating_add(u64::from(st.dec) + 1);
                            target_tb
                                .saturating_mul(tb_div)
                                .saturating_sub(gbus.cpu_cycles)
                                .max(1)
                        } else {
                            u64::MAX
                        }
                    };
                    let budget = u64::from(chunk_rem).min(cycles_to_dec) as u32;

                    let out = jit.step_block(core, &mut gbus, &*self.irq, budget, mem_view);
                    last_status = out.last_status;

                    let (step_cycles, consumed) = match out.last_status {
                        StepStatus::Retired { .. } => {
                            steps_retired = steps_retired.saturating_add(out.steps_retired);
                            cycles_retired = cycles_retired.saturating_add(out.cycles_retired);
                            (out.cycles_retired.max(1), out.steps_retired.max(1))
                        }
                        StepStatus::Idle => {
                            stop_batch = true;
                            (1, 1)
                        }
                        StepStatus::Checkstop => {
                            stop_batch = true;
                            (out.cycles_retired, out.steps_retired.max(1))
                        }
                    };

                    if step_cycles > 0 {
                        gbus.cpu_cycles = gbus.cpu_cycles.saturating_add(step_cycles);
                        let tb_tick = clock.cycles_to_tb_ticks(gbus.cpu_cycles);
                        if tb_tick > self.last_tb_tick {
                            let delta = tb_tick - self.last_tb_tick;
                            self.last_tb_tick = tb_tick;
                            core.tick_timebase(delta);
                        }
                    }

                    remaining = remaining.saturating_sub(consumed);
                    chunk_rem = chunk_rem.saturating_sub(consumed);

                    if stop_batch || gbus.mmio_touched || gbus.cpu_cycles >= next_event_cycle {
                        break;
                    }
                }
            } else {
                for _ in 0..chunk {
                    let pre_now = gbus.now.max(clock.cycles_to_ns(gbus.cpu_cycles));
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
                        let tb_tick = clock.cycles_to_tb_ticks(gbus.cpu_cycles);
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
            }

            let target = clock.cycles_to_ns(gbus.cpu_cycles);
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
                if let Some(ref mut jit) = self.jit
                    && self.ram.has_dma_dirty()
                {
                    for page in self.ram.take_dma_dirty_pages() {
                        jit.invalidate_code_page(page as u32);
                    }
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
                next_event_cycle = clock.deadline_ns_to_cycles(self.grackle.next_deadline_ns());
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
        self.cpu_cycles = self.clock.clock_domain().ticks_at(self.now);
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
            if let Some(ref mut jit) = self.jit {
                jit.flush_all();
            }
            let _ = self.ram.take_dma_dirty_pages();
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
        let cpu_mhz = spec.cpu_clock_mhz.unwrap_or(GOSSAMER_DEFAULT_CPU_MHZ);
        let clock = GossamerClock::from_mhz(cpu_mhz).ok_or_else(|| {
            BuildError::InvalidResource(format!(
                "unsupported CPU clock {cpu_mhz} MHz on apple.gossamer-rev-bc"
            ))
        })?;
        let mut ide0_drives: [Option<IdeDevice>; 2] = [None, None];
        let mut ide1_drives: [Option<IdeDevice>; 2] = [None, None];
        let mut scsi_targets: [Option<ScsiDevice>; SCSI_MAX_TARGETS] =
            std::array::from_fn(|_| None);
        let mut floppy_media: Option<Box<dyn BlockBackend>> = None;
        let mut has_removable_drive = false;
        let mut vram_size = RageProVramSize::Mib6;
        let mut monitor = MonitorPreset::DdcMultisync;
        let mut has_whisper_personality = false;
        let mut pci_slot_attachments: Vec<(PciAddress, Box<dyn rustyppc_devices::pci::PciDevice>)> =
            Vec::new();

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
            if attach.slot_id == PERSONALITY_SLOT {
                if attach.device_id != WHISPER_AUDIO_CARD_ID.0 {
                    return Err(BuildError::InvalidResource(format!(
                        "unsupported personality card '{}' in slot '{}'",
                        attach.device_id, attach.slot_id
                    )));
                }
                has_whisper_personality = true;
                continue;
            }
            if let Some((pci_addr, _irq_line)) = gossamer_pci_slot_route(&attach.slot_id) {
                let device = resources
                    .pci_devices
                    .remove(&attach.slot_id)
                    .ok_or_else(|| {
                        BuildError::InvalidResource(format!(
                            "missing PCI device instance for '{}' in slot '{}'",
                            attach.device_id, attach.slot_id
                        ))
                    })?;
                pci_slot_attachments.push((pci_addr, device));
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
        let davbus_codec: Option<Box<dyn DavBusCodec>> = if has_whisper_personality {
            assert!(
                i2c_bus.attach(TDA7433_ADDR7, Box::new(Tda7433::new())),
                "Gossamer TDA7433 I2C address 0x{TDA7433_ADDR7:02x} must be unique"
            );
            assert!(
                i2c_bus.attach(PERCH_EEPROM_ADDR7, Box::new(PerchEeprom::whisper_audio())),
                "Gossamer PERCH EEPROM I2C address 0x{PERCH_EEPROM_ADDR7:02x} must be unique"
            );
            Some(Box::new(ScreamerCodec::new(resources.audio.take())))
        } else {
            None
        };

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
            davbus_codec,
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
        // Attach validated PCI expansion cards (and any pre-supplied test/custom PCI slot devices).
        for (pci_addr, device) in pci_slot_attachments {
            assert!(
                grackle.attach_device(pci_addr, device),
                "Gossamer PCI expansion slot {pci_addr:?} must be free"
            );
        }
        for (slot_id, device) in resources.pci_devices {
            let (pci_addr, _) = gossamer_pci_slot_route(&slot_id).ok_or_else(|| {
                BuildError::InvalidResource(format!(
                    "unknown PCI expansion slot '{slot_id}' on apple.gossamer-rev-bc"
                ))
            })?;
            if !grackle.attach_device(pci_addr, device) {
                return Err(BuildError::InvalidResource(format!(
                    "duplicate PCI device attached to slot '{slot_id}'"
                )));
            }
        }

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

        let hid1_pll = mpc750::hid1_from_pll_cfg(clock.pll_cfg());
        let mut cpu = Cpu::ppc32(Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, hid1_pll));
        cpu.set_trace(Arc::clone(&trace));

        let jit = match spec.cpu_engine {
            CpuEngine::Jit => Some(
                Ppc32Jit::new(total_ram_bytes)
                    .map_err(|e| BuildError::InvalidResource(format!("JIT init failed: {e}")))?,
            ),
            CpuEngine::Interpreter => None,
        };

        if trace.is_enabled(TraceSubsystem::MACHINE, TraceLevel::Info) {
            trace.record(
                VirtTime::ZERO,
                None,
                TraceSubsystem::MACHINE,
                TraceLevel::Info,
                TraceKind::Text(format!(
                    "Gossamer board assembled: MPC750 @ {} ({}), {total_ram_mib} MiB SDRAM, {} MiB ATI Rage Pro ({}){}",
                    clock.display_mhz(),
                    spec.cpu_engine.as_str(),
                    vram_size as usize,
                    monitor.label(),
                    if has_whisper_personality {
                        ", Audio I/O Card"
                    } else {
                        ""
                    }
                )),
            );
        }

        let board = GossamerBoard {
            cpu,
            jit,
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
            clock,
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
        for clock in [
            GossamerClock::Mhz233,
            GossamerClock::Mhz266,
            GossamerClock::Mhz300,
            GossamerClock::Mhz333,
        ] {
            let domain = clock.clock_domain();
            for cycles in 0..4096u64 {
                assert_eq!(clock.cycles_to_ns(cycles), domain.time_for_ticks(cycles));
                assert_eq!(
                    clock.cycles_to_tb_ticks(cycles),
                    TIMEBASE_CLOCK.ticks_at(clock.cycles_to_ns(cycles))
                );
            }
            for cycles in [1_000_000u64, 1_000_000_000, 100_000_000_000] {
                assert_eq!(clock.cycles_to_ns(cycles), domain.time_for_ticks(cycles));
            }
            for deadline_ns in 1..4096u64 {
                let c = clock.deadline_ns_to_cycles(deadline_ns);
                assert!(clock.cycles_to_ns(c).as_nanos() >= deadline_ns);
                assert!(clock.cycles_to_ns(c - 1).as_nanos() < deadline_ns);
            }
            assert_eq!(clock.deadline_ns_to_cycles(0), 0);
            assert_eq!(clock.deadline_ns_to_cycles(u64::MAX), u64::MAX);
        }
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

    #[test]
    fn cpu_clocks_personality_and_pci_expansion_slots_wire_on_gossamer() {
        use crate::catalog::device::{DeviceCatalog, DeviceDescriptor, DeviceId};
        use crate::catalog::register_default_devices;
        use crate::machine::MachineFactory;
        use crate::spec::SlotAttachment;
        use crate::validate::{ValidationError, validate_spec};
        use rustyppc_devices::pci::{PciConfigSpace, PciDevice, PciHeaderInit};

        struct DummyPciCard {
            cfg: PciConfigSpace,
        }

        impl DummyPciCard {
            fn new(vendor: u16, device: u16) -> Self {
                Self {
                    cfg: PciConfigSpace::new(
                        PciHeaderInit {
                            vendor_id: vendor,
                            device_id: device,
                            revision_id: 0x01,
                            prog_if: 0x00,
                            subclass: 0x00,
                            class_code: 0x02,
                            header_type: 0x00,
                            subsystem_vendor_id: vendor,
                            subsystem_id: device,
                            interrupt_pin: 1,
                        },
                        &[],
                        None,
                    ),
                }
            }
        }

        impl Snapshotable for DummyPciCard {
            fn snapshot_id(&self) -> &'static str {
                "test.dummy_pci"
            }

            fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
                self.cfg.save_state(writer)
            }

            fn load_state(
                &mut self,
                version: u32,
                reader: &mut dyn SnapshotReader,
            ) -> SnapshotResult<()> {
                self.cfg.load_state(version, reader)
            }
        }

        impl PciDevice for DummyPciCard {
            fn config(&self) -> &PciConfigSpace {
                &self.cfg
            }

            fn config_mut(&mut self) -> &mut PciConfigSpace {
                &mut self.cfg
            }

            fn read_bar(
                &mut self,
                _bar_index: u8,
                _offset: u64,
                _size: AccessSize,
            ) -> BusResult<u64> {
                Ok(0)
            }

            fn write_bar(
                &mut self,
                _bar_index: u8,
                _offset: u64,
                _size: AccessSize,
                _value: u64,
            ) -> BusResult<()> {
                Ok(())
            }

            fn reset(&mut self, _hard: bool) {
                self.cfg.reset();
            }
        }

        static TEST_PCI_CARD: DeviceDescriptor = DeviceDescriptor {
            id: DeviceId("expansion.test-pci"),
            name: "Test PCI Card",
            category: DeviceCategory::Expansion,
            bus: BusKind::PCI32,
            params: &[],
        };

        let mut devices = DeviceCatalog::new();
        register_default_devices(&mut devices);
        assert!(devices.register(&TEST_PCI_CARD));
        let mut factory = MachineFactory::new();
        crate::boards::register_default_boards(&mut factory);

        // Verify all 4 CPU clock options set exact MPC750 HID1 PLL_CFG straps.
        let rom: Arc<[u8]> = Arc::from(vec![0u8; GOSSAMER_ROM_SIZE]);
        for (mhz, expected_hid1) in [
            (233u32, mpc750::hid1_from_pll_cfg(0b1110)),
            (266u32, mpc750::hid1_from_pll_cfg(0b1010)),
            (300u32, mpc750::hid1_from_pll_cfg(0b0111)),
            (333u32, mpc750::hid1_from_pll_cfg(0b1011)),
        ] {
            let mut spec = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
            spec.cpu_clock_mhz = Some(mhz);
            spec.dimm_mib = vec![128];
            spec.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);
            spec.slots.push(SlotAttachment::new(
                PERSONALITY_SLOT,
                WHISPER_AUDIO_CARD_ID.0,
            ));
            assert!(validate_spec(&spec, factory.catalog(), &devices).is_ok());

            let board = factory
                .build(&spec, &devices, BuildResources::with_rom(Arc::clone(&rom)))
                .expect("build with valid CPU clock");
            let Cpu::Ppc32(core) = board.cpu(CpuId(0)).unwrap();
            assert_eq!(core.state().hid1, expected_hid1);
        }

        // Unsupported CPU clock is rejected by validation.
        let mut bad_clock = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
        bad_clock.cpu_clock_mhz = Some(400);
        bad_clock.dimm_mib = vec![128];
        bad_clock.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);
        let errs = validate_spec(&bad_clock, factory.catalog(), &devices).unwrap_err();
        assert!(errs.contains(&ValidationError::UnsupportedCpuClock {
            machine_id: GOSSAMER_ID.0,
            mhz: 400,
        }));

        // All 3 PCI expansion slots enumerate at 00:0D.0, 00:0E.0, and 00:0F.0 via Grackle.
        let mut spec = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
        spec.dimm_mib = vec![128];
        spec.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);
        spec.slots
            .push(SlotAttachment::new("pci-slot-a", TEST_PCI_CARD.id.0));
        spec.slots
            .push(SlotAttachment::new("pci-slot-b", TEST_PCI_CARD.id.0));
        spec.slots
            .push(SlotAttachment::new("pci-slot-c", TEST_PCI_CARD.id.0));
        assert!(validate_spec(&spec, factory.catalog(), &devices).is_ok());

        let resources = BuildResources::with_rom(rom)
            .with_pci_device("pci-slot-a", Box::new(DummyPciCard::new(0x1011, 0x0019)))
            .with_pci_device("pci-slot-b", Box::new(DummyPciCard::new(0x10EC, 0x8139)))
            .with_pci_device("pci-slot-c", Box::new(DummyPciCard::new(0x1095, 0x0646)));
        let mut board = factory
            .build(&spec, &devices, resources)
            .expect("build with all 3 PCI expansion slots populated");

        let (_, bus) = board.cpu_and_bus_mut(CpuId(0)).unwrap();
        for (slot_id, expected_dev, expected_irq, expected_id_word) in [
            ("pci-slot-a", 0x0Du32, line::PCI_SLOT_A, 0x0019_1011u32),
            ("pci-slot-b", 0x0Eu32, line::PCI_SLOT_B, 0x8139_10ECu32),
            ("pci-slot-c", 0x0Fu32, line::PCI_SLOT_C, 0x0646_1095u32),
        ] {
            let (addr, irq_line) = gossamer_pci_slot_route(slot_id).expect("PCI slot route");
            assert_eq!(u32::from(addr.device), expected_dev);
            assert_eq!(irq_line, expected_irq);
            let cfg_addr = 0x8000_0000 | (expected_dev << 11);
            bus.write_u32(PhysAddr(0xFEC0_0000), cfg_addr.swap_bytes())
                .unwrap();
            let id_be = bus.read_u32(PhysAddr(0xFEE0_0000)).unwrap();
            assert_eq!(id_be.swap_bytes(), expected_id_word);
        }

        // Verify Whisper personality card presence gates Screamer CODEC_STATUS on Heathrow BAR0.
        let probe_screamer_status = |with_whisper: bool| -> u32 {
            let mut s = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
            s.dimm_mib = vec![128];
            s.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);
            if with_whisper {
                s.slots.push(SlotAttachment::new(
                    PERSONALITY_SLOT,
                    WHISPER_AUDIO_CARD_ID.0,
                ));
            }
            let mut b = factory
                .build(
                    &s,
                    &devices,
                    BuildResources::with_rom(Arc::from(vec![0u8; GOSSAMER_ROM_SIZE])),
                )
                .expect("build board for Whisper probe");
            let (_, mem) = b.cpu_and_bus_mut(CpuId(0)).unwrap();
            // Program Heathrow (00:10.0) BAR0 = 0xF300_0000 and enable MEM decoding.
            let heathrow_bar0_cfg = 0x8000_0000u32 | (16 << 11) | 0x10;
            mem.write_u32(PhysAddr(0xFEC0_0000), heathrow_bar0_cfg.swap_bytes())
                .unwrap();
            mem.write_u32(PhysAddr(0xFEE0_0000), 0xF300_0000u32.swap_bytes())
                .unwrap();
            let heathrow_cmd_cfg = 0x8000_0000u32 | (16 << 11) | 0x04;
            mem.write_u32(PhysAddr(0xFEC0_0000), heathrow_cmd_cfg.swap_bytes())
                .unwrap();
            mem.write_u32(PhysAddr(0xFEE0_0000), 0x0000_0002u32.swap_bytes())
                .unwrap();
            mem.read_u32(PhysAddr(0xF301_4020)).unwrap().swap_bytes()
        };
        assert_eq!(probe_screamer_status(true), 0x0040_3100);
        assert_eq!(probe_screamer_status(false), 0x0000_0000);
    }
}
