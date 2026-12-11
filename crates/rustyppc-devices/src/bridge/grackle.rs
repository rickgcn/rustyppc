//! Motorola `MPC106` (Grackle) PCI Bridge / Memory Controller (`MPC106UM`, Address Map B).
//!
//! Models the `MPC106` host bridge mounted at PCI `00:00.0`, its internal configuration
//! registers (`PICR1`/`PICR2`, `ESCR1`/`ESCR2`, `MCCR1..4`, SDRAM bank registers, and W1C
//! error status), and the five Address Map B physical windows (`CONFIG_ADDR`, `CONFIG_DATA`,
//! `PCI_MEM`, `PCI_LOW_MEM`, and `PCI_IO`) with 60x big-endian to PCI little-endian
//! byte-invariant lane conversion.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use rustyppc_core::addr::AddrRange;
use rustyppc_core::bus::{BusFault, BusResult, MmioDevice};
use rustyppc_core::endian::{self, AccessSize};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::pci::bus::PciBus;
use crate::pci::{PciAddress, PciConfigSpace, PciDevice, PciHeaderInit};

/// Address Map B physical windows (`MPC106UM Table 3-4`).
pub const PCI_MEM_BASE: u64 = 0x8000_0000;
pub const PCI_MEM_SIZE: u64 = 0x7D00_0000;
pub const PCI_LOW_MEM_BASE: u64 = 0xFD00_0000;
pub const PCI_LOW_MEM_SIZE: u64 = 0x0100_0000;
pub const PCI_IO_BASE: u64 = 0xFE00_0000;
pub const PCI_IO_SIZE: u64 = 0x00C0_0000;
pub const CONFIG_ADDR_BASE: u64 = 0xFEC0_0000;
pub const CONFIG_ADDR_SIZE: u64 = 0x0020_0000;
pub const CONFIG_DATA_BASE: u64 = 0xFEE0_0000;
pub const CONFIG_DATA_SIZE: u64 = 0x0010_0000;

/// Default `MPC106` Revision ID used on Gossamer Rev B/C boards (Grackle Rev 4.0).
pub const DEFAULT_REVISION_ID: u8 = 0x40;

const HOST_BRIDGE_ADDR: PciAddress = PciAddress {
    bus: 0,
    device: 0,
    function: 0,
};

/// `PICR1[TEA_EN]` (bit 10, `MPC106UM Table 3-35`): enables `TEA#` on bus errors / master abort.
const PICR1_TEA_EN: u32 = 1 << 10;

pub fn pci_mem_range() -> AddrRange {
    AddrRange::new(PCI_MEM_BASE, PCI_MEM_SIZE).expect("valid PCI_MEM_RANGE")
}

pub fn pci_low_mem_range() -> AddrRange {
    AddrRange::new(PCI_LOW_MEM_BASE, PCI_LOW_MEM_SIZE).expect("valid PCI_LOW_MEM_RANGE")
}

pub fn pci_io_range() -> AddrRange {
    AddrRange::new(PCI_IO_BASE, PCI_IO_SIZE).expect("valid PCI_IO_RANGE")
}

pub fn config_addr_range() -> AddrRange {
    AddrRange::new(CONFIG_ADDR_BASE, CONFIG_ADDR_SIZE).expect("valid CONFIG_ADDR_RANGE")
}

pub fn config_data_range() -> AddrRange {
    AddrRange::new(CONFIG_DATA_BASE, CONFIG_DATA_SIZE).expect("valid CONFIG_DATA_RANGE")
}

/// Internal PCI `00:00.0` configuration space of the `MPC106` host bridge (`MPC106UM Table 3-10`).
struct GrackleHostBridge {
    cfg: PciConfigSpace,
}

impl GrackleHostBridge {
    fn new(revision_id: u8) -> Self {
        let init = PciHeaderInit {
            vendor_id: 0x1057,
            device_id: 0x0002,
            revision_id,
            prog_if: 0x00,
            subclass: 0x00,
            class_code: 0x06,
            header_type: 0x00,
            subsystem_vendor_id: 0x0000,
            subsystem_id: 0x0000,
            interrupt_pin: 0x00,
        };
        let mut cfg = PciConfigSpace::new(init, &[], None);
        cfg.set_command_writable_mask(0x0146); // MEM | BUS_MASTER | PARITY | SERR
        let mut bridge = Self { cfg };
        bridge.apply_mpc106_defaults();
        bridge
    }

    fn apply_mpc106_defaults(&mut self) {
        self.cfg.reset();
        self.cfg.set_raw_u16(0x04, 0x0006); // PCI Command
        self.cfg.set_raw_u16(0x06, 0x0080); // PCI Status (Fast Back-to-Back Capable)
        self.cfg.set_raw_u8(0x0C, 0x08); // Cache Line Size = 32 bytes
        self.cfg.set_raw_u8(0x73, 0xCD); // Reserved default
        self.cfg.set_raw_u32(0xA8, 0xFF00_0010); // PICR1 (Address Map B: bit 16 == 0)
        self.cfg.set_raw_u32(0xAC, 0x000C_060C); // PICR2
        self.cfg.set_raw_u8(0xBA, 0x04); // Alternate OS-visible params 1
        self.cfg.set_raw_u8(0xC0, 0x01); // Error enabling 1
        self.cfg.set_raw_u32(0xE0, 0x0FFF_0042); // ESCR1
        self.cfg.set_raw_u32(0xE8, 0x0000_0020); // ESCR2
        self.cfg.set_raw_u32(0xF0, 0xFF02_0000); // MCCR1
        self.cfg.set_raw_u32(0xF4, 0x0000_0003); // MCCR2
        self.cfg.set_raw_u32(0xF8, 0x0000_0000); // MCCR3
        self.cfg.set_raw_u32(0xFC, 0x0010_0000); // MCCR4
    }
}

impl Snapshotable for GrackleHostBridge {
    fn snapshot_id(&self) -> &'static str {
        "bridge.grackle.host"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        self.cfg.save_state(writer)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.cfg.load_state(version, reader)
    }
}

impl PciDevice for GrackleHostBridge {
    fn config(&self) -> &PciConfigSpace {
        &self.cfg
    }

    fn config_mut(&mut self) -> &mut PciConfigSpace {
        &mut self.cfg
    }

    fn write_config(&mut self, offset: u8, size: AccessSize, value: u32) {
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

        for (i, &b) in bytes[..len].iter().enumerate() {
            let reg = (start + i) as u8;
            match reg {
                // Standard PCI header delegated to PciConfigSpace (except RO Cache Line Size 0x0C).
                0x00..=0x0B | 0x0D..=0x3F => {
                    self.cfg.write(reg, AccessSize::U8, u32::from(b));
                }
                // Read-only MPC106 host registers: cache line size, bus number, disconnect,
                // special cycle, error address, and modified memory status.
                0x0C | 0x40 | 0x42 | 0x44..=0x45 | 0xC8..=0xCB | 0xE4..=0xE7 | 0xEC..=0xEF => {}
                // W1C error detection / bus error status registers (`MPC106UM Table 3-10`).
                0xC1 | 0xC3 | 0xC5 | 0xC7 => {
                    let cur = self.cfg.read(reg, AccessSize::U8) as u8;
                    self.cfg.set_raw_u8(reg, cur & !b);
                }
                // Writable MPC106 configuration registers (SDRAM banks, PICR1/2, MCCR1..4, etc.).
                _ => self.cfg.set_raw_u8(reg, b),
            }
        }
    }

    fn reset(&mut self, _hard: bool) {
        self.apply_mpc106_defaults();
    }
}

struct GrackleState {
    config_addr: u32,
    last_tick_now: VirtTime,
    pci_bus: PciBus,
    trace: Arc<dyn TraceSink>,
}

impl GrackleState {
    fn new(revision_id: u8) -> Self {
        let mut pci_bus = PciBus::new();
        let attached = pci_bus.attach(
            HOST_BRIDGE_ADDR,
            Box::new(GrackleHostBridge::new(revision_id)),
        );
        debug_assert!(attached);
        Self {
            config_addr: 0,
            last_tick_now: VirtTime::ZERO,
            pci_bus,
            trace: Arc::new(NullTrace),
        }
    }

    fn sync_before_access(
        &mut self,
        clock_ns: &AtomicU64,
        next_deadline_ns: &AtomicU64,
    ) -> VirtTime {
        let now = VirtTime::from_nanos(clock_ns.load(Ordering::Relaxed));
        if now.as_nanos() >= next_deadline_ns.load(Ordering::Relaxed) {
            self.pci_bus.tick(now);
            self.last_tick_now = now;
            self.refresh_deadline(now, next_deadline_ns);
        } else if now > self.last_tick_now {
            self.pci_bus.set_now(now);
        }
        now
    }

    fn refresh_deadline(&self, now: VirtTime, next_deadline_ns: &AtomicU64) {
        let deadline = self
            .pci_bus
            .next_deadline(now)
            .map_or(u64::MAX, VirtTime::as_nanos);
        next_deadline_ns.store(deadline, Ordering::Release);
    }

    fn host_read_u32(&self, offset: u8) -> u32 {
        self.pci_bus
            .device(HOST_BRIDGE_ADDR)
            .expect("host bridge always attached")
            .config()
            .read(offset, AccessSize::U32)
    }

    fn tea_enabled(&self) -> bool {
        (self.host_read_u32(0xA8) & PICR1_TEA_EN) != 0
    }

    fn master_abort_read(&self, now: VirtTime, addr: u64, size: AccessSize) -> BusResult<u64> {
        let tea = self.tea_enabled();
        let lvl = if tea {
            TraceLevel::Warn
        } else {
            TraceLevel::Debug
        };
        if self.trace.is_enabled(TraceSubsystem::BRIDGE, lvl) {
            self.trace.record(
                now,
                None,
                TraceSubsystem::BRIDGE,
                lvl,
                TraceKind::Text(format!(
                    "master abort read[{}] {addr:#010X}{}",
                    size.byte_len(),
                    if tea { " (TEA#)" } else { "" }
                )),
            );
        }
        if tea {
            Err(BusFault::TransferError)
        } else {
            Ok(size.mask())
        }
    }

    fn master_abort_write(
        &self,
        now: VirtTime,
        addr: u64,
        size: AccessSize,
        value: u64,
    ) -> BusResult<()> {
        let tea = self.tea_enabled();
        let lvl = if tea {
            TraceLevel::Warn
        } else {
            TraceLevel::Debug
        };
        if self.trace.is_enabled(TraceSubsystem::BRIDGE, lvl) {
            self.trace.record(
                now,
                None,
                TraceSubsystem::BRIDGE,
                lvl,
                TraceKind::Text(format!(
                    "master abort write[{}] {addr:#010X} = {value:#X}{}",
                    size.byte_len(),
                    if tea { " (TEA#)" } else { "" }
                )),
            );
        }
        if tea {
            Err(BusFault::TransferError)
        } else {
            Ok(())
        }
    }

    fn read_pci_mem_timed(
        &mut self,
        now: VirtTime,
        pci_addr: u32,
        size: AccessSize,
    ) -> BusResult<(u64, bool)> {
        if size == AccessSize::U64 {
            let (hi, d0) = self.read_pci_mem_timed(now, pci_addr, AccessSize::U32)?;
            let (lo, d1) =
                self.read_pci_mem_timed(now, pci_addr.wrapping_add(4), AccessSize::U32)?;
            return Ok(((hi << 32) | lo, d0 || d1));
        }
        match self.pci_bus.read_memory_timed(pci_addr, size, now) {
            Ok((pci_val, dirty)) => Ok((endian::swap_for_size(pci_val, size), dirty)),
            Err(BusFault::Unmapped) => self
                .master_abort_read(now, u64::from(pci_addr), size)
                .map(|v| (v, false)),
            Err(err) => Err(err),
        }
    }

    fn write_pci_mem(
        &mut self,
        now: VirtTime,
        pci_addr: u32,
        size: AccessSize,
        value: u64,
    ) -> BusResult<()> {
        if size == AccessSize::U64 {
            self.write_pci_mem(now, pci_addr, AccessSize::U32, value >> 32)?;
            return self.write_pci_mem(
                now,
                pci_addr.wrapping_add(4),
                AccessSize::U32,
                value & 0xFFFF_FFFF,
            );
        }
        let pci_val = endian::swap_for_size(value, size);
        match self.pci_bus.write_memory(pci_addr, size, pci_val) {
            Ok(()) => Ok(()),
            Err(BusFault::Unmapped) => {
                self.master_abort_write(now, u64::from(pci_addr), size, value)
            }
            Err(err) => Err(err),
        }
    }

    fn read_pci_io(&mut self, now: VirtTime, pci_io_addr: u32, size: AccessSize) -> BusResult<u64> {
        if size == AccessSize::U64 {
            let hi = self.read_pci_io(now, pci_io_addr, AccessSize::U32)?;
            let lo = self.read_pci_io(now, pci_io_addr.wrapping_add(4), AccessSize::U32)?;
            return Ok((hi << 32) | lo);
        }
        match self.pci_bus.read_io(pci_io_addr, size) {
            Ok(pci_val) => Ok(endian::swap_for_size(pci_val, size)),
            Err(BusFault::Unmapped) => self.master_abort_read(now, u64::from(pci_io_addr), size),
            Err(err) => Err(err),
        }
    }

    fn write_pci_io(
        &mut self,
        now: VirtTime,
        pci_io_addr: u32,
        size: AccessSize,
        value: u64,
    ) -> BusResult<()> {
        if size == AccessSize::U64 {
            self.write_pci_io(now, pci_io_addr, AccessSize::U32, value >> 32)?;
            return self.write_pci_io(
                now,
                pci_io_addr.wrapping_add(4),
                AccessSize::U32,
                value & 0xFFFF_FFFF,
            );
        }
        let pci_val = endian::swap_for_size(value, size);
        match self.pci_bus.write_io(pci_io_addr, size, pci_val) {
            Ok(()) => Ok(()),
            Err(BusFault::Unmapped) => {
                self.master_abort_write(now, u64::from(pci_io_addr), size, value)
            }
            Err(err) => Err(err),
        }
    }

    fn reset(&mut self, hard: bool) {
        self.config_addr = 0;
        if hard {
            self.last_tick_now = VirtTime::ZERO;
        }
        self.pci_bus.reset(hard);
    }
}

/// Shared handle to an `MPC106` Grackle bridge and its attached [`PciBus`].
#[derive(Clone)]
pub struct Grackle {
    state: Arc<Mutex<GrackleState>>,
    clock_ns: Arc<AtomicU64>,
    next_deadline_ns: Arc<AtomicU64>,
}

impl Grackle {
    pub fn new(revision_id: u8) -> Self {
        Self {
            state: Arc::new(Mutex::new(GrackleState::new(revision_id))),
            clock_ns: Arc::new(AtomicU64::new(0)),
            next_deadline_ns: Arc::new(AtomicU64::new(u64::MAX)),
        }
    }

    pub fn set_trace(&self, trace: Arc<dyn TraceSink>) {
        self.state.lock().unwrap().trace = trace;
    }

    /// Attaches a PCI device at `addr` (slot `00:00.0` is reserved for the host bridge itself).
    pub fn attach_device(&self, addr: PciAddress, device: Box<dyn PciDevice>) -> bool {
        let mut st = self.state.lock().unwrap();
        let attached = st.pci_bus.attach(addr, device);
        if attached {
            let now = VirtTime::from_nanos(self.clock_ns.load(Ordering::Relaxed));
            st.refresh_deadline(now, &self.next_deadline_ns);
        }
        attached
    }

    /// Publishes the board's current virtual timestamp lock-free so lazy MMIO accesses observe
    /// exact time without taking the bridge lock on every CPU instruction.
    pub fn set_now(&self, now: VirtTime) {
        self.clock_ns.store(now.as_nanos(), Ordering::Relaxed);
    }

    /// Lock-free check returning `true` when at least one attached PCI device has a deadline due
    /// at or before `now`.
    #[inline]
    pub fn is_tick_due(&self, now: VirtTime) -> bool {
        now.as_nanos() >= self.next_deadline_ns.load(Ordering::Acquire)
    }

    /// Returns the cached earliest PCI device deadline in virtual nanoseconds (`u64::MAX` if none).
    #[inline]
    pub fn next_deadline_ns(&self) -> u64 {
        self.next_deadline_ns.load(Ordering::Acquire)
    }

    /// Advances all devices attached to Grackle's PCI bus up to virtual timestamp `now` and
    /// refreshes the lock-free next-deadline cache.
    pub fn tick(&self, now: VirtTime) {
        self.clock_ns.store(now.as_nanos(), Ordering::Relaxed);
        let mut st = self.state.lock().unwrap();
        st.pci_bus.tick(now);
        st.last_tick_now = now;
        st.refresh_deadline(now, &self.next_deadline_ns);
    }

    /// Returns the earliest event deadline across all devices on Grackle's PCI bus.
    pub fn next_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        self.state.lock().unwrap().pci_bus.next_deadline(now)
    }

    pub fn picr1(&self) -> u32 {
        self.state.lock().unwrap().host_read_u32(0xA8)
    }

    /// Direct PCI Memory-space read (`0x8000_0000..0xFD00_0000`) bypassing `AddressSpace` region
    /// lookup. Returns `(host_60x_value, deadline_changed)` with exact lazy deadline refresh.
    #[inline]
    pub fn read_pci_mem_fast(
        &self,
        pci_addr: u32,
        size: AccessSize,
        now: VirtTime,
    ) -> BusResult<(u64, bool)> {
        let mut st = self.state.lock().unwrap();
        let mut dl_changed = false;
        if now.as_nanos() >= self.next_deadline_ns.load(Ordering::Relaxed) {
            st.pci_bus.tick(now);
            st.last_tick_now = now;
            st.refresh_deadline(now, &self.next_deadline_ns);
            dl_changed = true;
        }
        let (val, dirty) = st.read_pci_mem_timed(now, pci_addr, size)?;
        if dirty {
            st.refresh_deadline(now, &self.next_deadline_ns);
            dl_changed = true;
        }
        Ok((val, dl_changed))
    }

    pub fn mccr1(&self) -> u32 {
        self.state.lock().unwrap().host_read_u32(0xF0)
    }

    pub fn memory_bank_enable(&self) -> u8 {
        self.state
            .lock()
            .unwrap()
            .pci_bus
            .device(HOST_BRIDGE_ADDR)
            .expect("host bridge always attached")
            .config()
            .read(0xA0, AccessSize::U8) as u8
    }

    /// Primary MMIO window for `CONFIG_ADDR` (`0xFEC0_0000..0xFEE0_0000`).
    ///
    /// Owns snapshot serialization and reset propagation for the entire Grackle bridge and PCI bus.
    pub fn config_addr_window(&self) -> GrackleWindow {
        self.window(WindowKind::ConfigAddr)
    }

    pub fn config_data_window(&self) -> GrackleWindow {
        self.window(WindowKind::ConfigData)
    }

    pub fn pci_mem_window(&self) -> GrackleWindow {
        self.window(WindowKind::PciMem)
    }

    pub fn pci_low_mem_window(&self) -> GrackleWindow {
        self.window(WindowKind::PciLowMem)
    }

    pub fn pci_io_window(&self) -> GrackleWindow {
        self.window(WindowKind::PciIo)
    }

    /// Low-priority fallback window for unpopulated RAM and reserved 60x address holes.
    ///
    /// Floats high (`0xFFFF_FFFF`) and ignores writes when `PICR1[TEA_EN]` is clear, or raises
    /// [`BusFault::TransferError`] when `PICR1[TEA_EN]` is set (`MPC106UM §3.2, §9`).
    pub fn unmapped_window(&self) -> GrackleWindow {
        self.window(WindowKind::Unmapped)
    }

    fn window(&self, kind: WindowKind) -> GrackleWindow {
        GrackleWindow {
            state: Arc::clone(&self.state),
            clock_ns: Arc::clone(&self.clock_ns),
            next_deadline_ns: Arc::clone(&self.next_deadline_ns),
            kind,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WindowKind {
    ConfigAddr,
    ConfigData,
    PciMem,
    PciLowMem,
    PciIo,
    Unmapped,
}

/// Physical address-space window adapter for [`Grackle`].
pub struct GrackleWindow {
    state: Arc<Mutex<GrackleState>>,
    clock_ns: Arc<AtomicU64>,
    next_deadline_ns: Arc<AtomicU64>,
    kind: WindowKind,
}

impl Snapshotable for GrackleWindow {
    fn snapshot_id(&self) -> &'static str {
        match self.kind {
            WindowKind::ConfigAddr => "bridge.grackle",
            WindowKind::ConfigData => "bridge.grackle.config_data",
            WindowKind::PciMem => "bridge.grackle.pci_mem",
            WindowKind::PciLowMem => "bridge.grackle.pci_low_mem",
            WindowKind::PciIo => "bridge.grackle.pci_io",
            WindowKind::Unmapped => "bridge.grackle.unmapped",
        }
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        if self.kind != WindowKind::ConfigAddr {
            return Ok(());
        }
        let st = self.state.lock().unwrap();
        writer.write_u32(st.config_addr)?;
        writer.write_u32(st.pci_bus.snapshot_version())?;
        st.pci_bus.save_state(writer)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        if self.kind != WindowKind::ConfigAddr {
            return Ok(());
        }
        let mut st = self.state.lock().unwrap();
        st.config_addr = reader.read_u32()?;
        let bus_ver = reader.read_u32()?;
        st.pci_bus.load_state(bus_ver, reader)?;
        let now = VirtTime::from_nanos(self.clock_ns.load(Ordering::Relaxed));
        st.last_tick_now = now;
        st.refresh_deadline(now, &self.next_deadline_ns);
        Ok(())
    }
}

impl MmioDevice for GrackleWindow {
    fn read(&mut self, offset: u64, size: AccessSize) -> BusResult<u64> {
        let mut st = self.state.lock().unwrap();
        match self.kind {
            WindowKind::ConfigAddr => {
                if size == AccessSize::U32 {
                    Ok(endian::swap_for_size(
                        u64::from(st.config_addr),
                        AccessSize::U32,
                    ))
                } else {
                    let shift = ((offset & 3) * 8) as u32;
                    let sub = (st.config_addr >> shift) & (size.mask() as u32);
                    Ok(endian::swap_for_size(u64::from(sub), size))
                }
            }
            WindowKind::ConfigData => {
                let Some((addr, base_reg)) = PciAddress::from_config_addr(st.config_addr) else {
                    return Ok(size.mask());
                };
                if addr.device == 31 {
                    return Ok(size.mask());
                }
                let reg = base_reg | ((offset as u8) & 3);
                let pci_val = st.pci_bus.read_config(addr, reg, size);
                Ok(endian::swap_for_size(u64::from(pci_val), size))
            }
            WindowKind::PciMem => {
                let now = st.sync_before_access(&self.clock_ns, &self.next_deadline_ns);
                let pci_addr = (PCI_MEM_BASE + offset) as u32;
                let (val, dirty) = st.read_pci_mem_timed(now, pci_addr, size)?;
                if dirty {
                    st.refresh_deadline(now, &self.next_deadline_ns);
                }
                Ok(val)
            }
            WindowKind::PciLowMem => {
                let now = st.sync_before_access(&self.clock_ns, &self.next_deadline_ns);
                let pci_addr = offset as u32;
                let (val, dirty) = st.read_pci_mem_timed(now, pci_addr, size)?;
                if dirty {
                    st.refresh_deadline(now, &self.next_deadline_ns);
                }
                Ok(val)
            }
            WindowKind::PciIo => {
                let now = st.sync_before_access(&self.clock_ns, &self.next_deadline_ns);
                let pci_io_addr = offset as u32;
                st.read_pci_io(now, pci_io_addr, size)
            }
            WindowKind::Unmapped => {
                let now = VirtTime::from_nanos(self.clock_ns.load(Ordering::Relaxed));
                st.master_abort_read(now, offset, size)
            }
        }
    }

    fn write(&mut self, offset: u64, size: AccessSize, value: u64) -> BusResult<()> {
        let mut st = self.state.lock().unwrap();
        match self.kind {
            WindowKind::ConfigAddr => {
                let pci_val = endian::swap_for_size(value, size) as u32;
                if size == AccessSize::U32 {
                    st.config_addr = pci_val & 0x80FF_FFFC;
                } else {
                    let shift = ((offset & 3) * 8) as u32;
                    let mask = (size.mask() as u32) << shift;
                    st.config_addr =
                        ((st.config_addr & !mask) | ((pci_val << shift) & mask)) & 0x80FF_FFFC;
                }
                Ok(())
            }
            WindowKind::ConfigData => {
                let Some((addr, base_reg)) = PciAddress::from_config_addr(st.config_addr) else {
                    return Ok(());
                };
                if addr.device == 31 {
                    return Ok(());
                }
                let reg = base_reg | ((offset as u8) & 3);
                let pci_val = endian::swap_for_size(value, size) as u32;
                let has_dev = st.pci_bus.device(addr).is_some();
                st.pci_bus.write_config(addr, reg, size, pci_val);
                if has_dev {
                    let is_bar_assign = (0x10..=0x27).contains(&reg)
                        && (reg & 3) == 0
                        && size == AccessSize::U32
                        && pci_val != 0
                        && pci_val != 0xFFFF_FFFF
                        && pci_val != 0xFFFF_FFFE;
                    let is_cmd = reg == 0x04 && pci_val != 0;
                    if (is_bar_assign || is_cmd)
                        && st.trace.is_enabled(TraceSubsystem::PCI, TraceLevel::Info)
                    {
                        let now = VirtTime::from_nanos(self.clock_ns.load(Ordering::Relaxed));
                        let msg = if is_bar_assign {
                            let bar_idx = (reg - 0x10) / 4;
                            format!(
                                "{:02X}:{:02X}.{} BAR{bar_idx} <- {pci_val:#010X}",
                                addr.bus, addr.device, addr.function
                            )
                        } else {
                            format!(
                                "{:02X}:{:02X}.{} CMD <- {:#06X}",
                                addr.bus,
                                addr.device,
                                addr.function,
                                pci_val & 0xFFFF
                            )
                        };
                        st.trace.record(
                            now,
                            None,
                            TraceSubsystem::PCI,
                            TraceLevel::Info,
                            TraceKind::Text(msg),
                        );
                    } else if st.trace.is_enabled(TraceSubsystem::PCI, TraceLevel::Debug) {
                        let now = VirtTime::from_nanos(self.clock_ns.load(Ordering::Relaxed));
                        st.trace.record(
                            now,
                            None,
                            TraceSubsystem::PCI,
                            TraceLevel::Debug,
                            TraceKind::Text(format!(
                                "{:02X}:{:02X}.{} cfg[{reg:#04X}] W[{}] <- {pci_val:#X}",
                                addr.bus,
                                addr.device,
                                addr.function,
                                size.byte_len()
                            )),
                        );
                    }
                }
                Ok(())
            }
            WindowKind::PciMem => {
                let now = st.sync_before_access(&self.clock_ns, &self.next_deadline_ns);
                let pci_addr = (PCI_MEM_BASE + offset) as u32;
                let res = st.write_pci_mem(now, pci_addr, size, value);
                st.refresh_deadline(now, &self.next_deadline_ns);
                res
            }
            WindowKind::PciLowMem => {
                let now = st.sync_before_access(&self.clock_ns, &self.next_deadline_ns);
                let pci_addr = offset as u32;
                let res = st.write_pci_mem(now, pci_addr, size, value);
                st.refresh_deadline(now, &self.next_deadline_ns);
                res
            }
            WindowKind::PciIo => {
                let now = st.sync_before_access(&self.clock_ns, &self.next_deadline_ns);
                let pci_io_addr = offset as u32;
                let res = st.write_pci_io(now, pci_io_addr, size, value);
                st.refresh_deadline(now, &self.next_deadline_ns);
                res
            }
            WindowKind::Unmapped => {
                let now = VirtTime::from_nanos(self.clock_ns.load(Ordering::Relaxed));
                st.master_abort_write(now, offset, size, value)
            }
        }
    }

    fn reset(&mut self, hard: bool) {
        if self.kind == WindowKind::ConfigAddr {
            let mut st = self.state.lock().unwrap();
            if hard {
                self.clock_ns.store(0, Ordering::Relaxed);
            }
            st.reset(hard);
            let now = VirtTime::from_nanos(self.clock_ns.load(Ordering::Relaxed));
            st.refresh_deadline(now, &self.next_deadline_ns);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pci::{BarKind, BarSpec, CMD_MEM_ENABLE};

    struct SimpleBarDev {
        cfg: PciConfigSpace,
        reg: u32,
    }

    impl SimpleBarDev {
        fn new() -> Self {
            let init = PciHeaderInit {
                vendor_id: 0x106B,
                device_id: 0x0010,
                revision_id: 0x01,
                prog_if: 0,
                subclass: 0,
                class_code: 0xFF,
                header_type: 0,
                subsystem_vendor_id: 0,
                subsystem_id: 0,
                interrupt_pin: 1,
            };
            let bars = [BarSpec {
                index: 0,
                kind: BarKind::Memory32 {
                    prefetchable: false,
                },
                size: 0x8_0000,
            }];
            Self {
                cfg: PciConfigSpace::new(init, &bars, None),
                reg: 0,
            }
        }
    }

    impl Snapshotable for SimpleBarDev {
        fn snapshot_id(&self) -> &'static str {
            "test.simple_bar"
        }
        fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
            self.cfg.save_state(writer)?;
            writer.write_u32(self.reg)
        }
        fn load_state(
            &mut self,
            version: u32,
            reader: &mut dyn SnapshotReader,
        ) -> SnapshotResult<()> {
            self.cfg.load_state(version, reader)?;
            self.reg = reader.read_u32()?;
            Ok(())
        }
    }

    impl PciDevice for SimpleBarDev {
        fn config(&self) -> &PciConfigSpace {
            &self.cfg
        }
        fn config_mut(&mut self) -> &mut PciConfigSpace {
            &mut self.cfg
        }
        fn read_bar(&mut self, bar_index: u8, offset: u64, size: AccessSize) -> BusResult<u64> {
            if bar_index == 0 && offset == 0x20 && size == AccessSize::U32 {
                Ok(u64::from(self.reg))
            } else {
                Err(BusFault::Unmapped)
            }
        }
        fn write_bar(
            &mut self,
            bar_index: u8,
            offset: u64,
            size: AccessSize,
            value: u64,
        ) -> BusResult<()> {
            if bar_index == 0 && offset == 0x20 && size == AccessSize::U32 {
                self.reg = value as u32;
                Ok(())
            } else {
                Err(BusFault::Unmapped)
            }
        }
    }

    /// Simulates a 60x `stwbrx` store (PowerPC byte-reverses value onto big-endian 60x bus).
    fn stwbrx_mmio(win: &mut GrackleWindow, offset: u64, val: u32) -> BusResult<()> {
        win.write(offset, AccessSize::U32, u64::from(val.swap_bytes()))
    }

    /// Simulates a 60x `lwbrx` load (PowerPC byte-reverses 60x bus word back into register).
    fn lwbrx_mmio(win: &mut GrackleWindow, offset: u64) -> BusResult<u32> {
        Ok((win.read(offset, AccessSize::U32)? as u32).swap_bytes())
    }

    #[test]
    fn host_bridge_config_space_defaults_byte_lanes_and_bar_routing() {
        let grackle = Grackle::new(DEFAULT_REVISION_ID);
        let heathrow_slot = PciAddress::new(0, 16, 0).unwrap();
        assert!(!grackle.attach_device(HOST_BRIDGE_ADDR, Box::new(SimpleBarDev::new())));
        assert!(grackle.attach_device(heathrow_slot, Box::new(SimpleBarDev::new())));

        let mut cfg_addr = grackle.config_addr_window();
        let mut cfg_data = grackle.config_data_window();
        let mut pci_mem = grackle.pci_mem_window();

        // Read MPC106 Vendor/Device ID via stwbrx/lwbrx (MPC106UM p.375 idiom).
        stwbrx_mmio(
            &mut cfg_addr,
            0x0CF8,
            HOST_BRIDGE_ADDR.encode_config_addr(0x00),
        )
        .unwrap();
        assert_eq!(lwbrx_mmio(&mut cfg_data, 0x0CFC).unwrap(), 0x0002_1057);

        // Single-byte reads at +0 and +1 see little-endian low and high bytes of Vendor ID 0x1057.
        assert_eq!(cfg_data.read(0x0CFC, AccessSize::U8).unwrap(), 0x57);
        assert_eq!(cfg_data.read(0x0CFD, AccessSize::U8).unwrap(), 0x10);

        // Verify PICR1 and MCCR1 reset defaults.
        assert_eq!(grackle.picr1(), 0xFF00_0010);
        assert_eq!(grackle.mccr1(), 0xFF02_0000);

        // Program Heathrow BAR0 = 0xF300_0000 and enable Memory Space in PCI Command.
        stwbrx_mmio(&mut cfg_addr, 0, heathrow_slot.encode_config_addr(0x10)).unwrap();
        stwbrx_mmio(&mut cfg_data, 0, 0xF300_0000).unwrap();
        stwbrx_mmio(&mut cfg_addr, 0, heathrow_slot.encode_config_addr(0x04)).unwrap();
        stwbrx_mmio(&mut cfg_data, 0, u32::from(CMD_MEM_ENABLE)).unwrap();

        // Access Heathrow BAR0 + 0x20 via PCI_MEM window (0xF300_0020 -> offset 0x7300_0020).
        let bar_off = 0xF300_0020 - PCI_MEM_BASE;
        stwbrx_mmio(&mut pci_mem, bar_off, 0x1234_5678).unwrap();
        assert_eq!(lwbrx_mmio(&mut pci_mem, bar_off).unwrap(), 0x1234_5678);

        // Unmapped PCI address returns all-ones while PICR1[TEA_EN] == 0.
        assert_eq!(
            pci_mem.read(0x1000_0000, AccessSize::U32).unwrap(),
            0xFFFF_FFFF
        );

        // Enabling PICR1[TEA_EN] (bit 10) converts Master Abort into BusFault::TransferError.
        stwbrx_mmio(&mut cfg_addr, 0, HOST_BRIDGE_ADDR.encode_config_addr(0xA8)).unwrap();
        let new_picr1 = grackle.picr1() | PICR1_TEA_EN;
        stwbrx_mmio(&mut cfg_data, 0, new_picr1).unwrap();
        assert_eq!(
            pci_mem.read(0x1000_0000, AccessSize::U32),
            Err(BusFault::TransferError)
        );
    }
}
