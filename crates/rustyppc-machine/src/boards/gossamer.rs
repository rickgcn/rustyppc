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
//! - **Onboard audio, storage, and Ethernet cells**: Handled as zero-returning stubs inside
//!   Heathrow until their respective device models land.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use rustyppc_core::addr::AddrRange;
use rustyppc_core::bus::{BusFault, BusResult, MmioDevice};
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
use rustyppc_devices::input::HostInputEvent;
use rustyppc_devices::irq::heathrow::{HeathrowIrq, line};
use rustyppc_devices::macio::heathrow::{HEATHROW_PCI_ADDR, Heathrow, HeathrowConfig};
use rustyppc_devices::macio::nvram::HeathrowNvram;
use rustyppc_devices::pmu::PowerSink;
use rustyppc_devices::pmu::cuda::{DEFAULT_RTC_MAC_SECS, PRAM_SIZE};
use rustyppc_devices::serial::{NullSerial, SerialBackend};
use rustyppc_devices::video::NullDisplay;
use rustyppc_devices::video::ati_rage_pro::{
    ATI_RAGE_PRO_PCI_ADDR, AtiRagePro, AtiRageProConfig, RageProVramSize,
};

use crate::catalog::device::BusKind;
use crate::catalog::machine::{
    CpuTopology, MachineDescriptor, MachineFamily, MachineId, MemoryTopology, RomSpec,
    SlotDescriptor,
};
use crate::machine::{BuildError, BuildResources, Machine, MachineBuilder, StepOutcome};
use crate::runtime::address_space::AddressSpace;
use crate::runtime::memory::GuestMemory;
use crate::runtime::power::PowerControl;
use crate::spec::MachineSpec;

/// Stable machine registry identifier for Power Macintosh G3 (Beige) Rev B/C.
pub const GOSSAMER_ID: MachineId = MachineId("apple.gossamer-rev-bc");

/// Expected size of the Old World Gossamer system ROM image (4 MiB).
pub const GOSSAMER_ROM_SIZE: usize = 4 * 1024 * 1024;

const BOARD_ID_BASE: u64 = 0xFF00_0000;
const BOARD_ID_SIZE: u64 = 0x10;
/// Gossamer Rev B/C board strap register at `0xFF00_0004`:
/// desktop family (`0x3`), SDRAM, Audio I/O personality, and `66.82 MHz` bus strap (`bits 3:1 = 6`).
const GOSSAMER_BOARD_ID: u16 = 0x300C;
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

const GOSSAMER_SLOTS: [SlotDescriptor; 3] = [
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

/// Executable Power Macintosh G3 (Beige) board instance.
pub struct GossamerBoard {
    cpu: Cpu,
    ram: Arc<GuestMemory>,
    bus: AddressSpace,
    grackle: Grackle,
    irq: Arc<HeathrowIrq>,
    power: Arc<PowerControl>,
    io_wake: Arc<AtomicBool>,
    adb_bus: Arc<Mutex<AdbBus>>,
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
        let status = self.cpu.step(&mut self.bus, self.irq.as_ref());
        let step_cycles = match status {
            StepStatus::Retired { cycles } => u64::from(cycles.max(1)),
            StepStatus::Idle => 1,
            StepStatus::Checkstop => 0,
        };
        if step_cycles > 0 {
            self.cpu_cycles = self.cpu_cycles.saturating_add(step_cycles);
            let target = CPU_CLOCK.time_for_ticks(self.cpu_cycles);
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
        if !spec.slots.is_empty() {
            return Err(BuildError::InvalidResource(
                "PCI expansion slot devices are not yet wired on apple.gossamer-rev-bc".to_string(),
            ));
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

        let mut adb = AdbBus::new();
        adb.attach(Box::new(AdbKeyboard::new()));
        adb.attach(Box::new(AdbMouse::new()));
        let adb_bus = Arc::new(Mutex::new(adb));

        let heathrow = Heathrow::new(HeathrowConfig {
            irq: Arc::clone(&irq),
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
            trace: Arc::clone(&trace),
        });
        let nvram = heathrow.nvram_handle();
        let pram = heathrow.pram_handle();

        let display = resources
            .display
            .take()
            .unwrap_or_else(|| Arc::new(NullDisplay));
        let ati_gpu = AtiRagePro::new(AtiRageProConfig {
            vram_size: RageProVramSize::Mib6,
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
            rom,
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
                    "Gossamer board assembled: MPC750 @ 266.67 MHz, {total_ram_mib} MiB SDRAM, 6 MiB ATI Rage Pro"
                )),
            );
        }

        let board = GossamerBoard {
            cpu,
            ram,
            bus,
            grackle,
            irq,
            power,
            io_wake,
            adb_bus,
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
}
