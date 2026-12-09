//! Apple Heathrow Mac I/O ASIC (`0x106B:0x0010`, `G3DEVNOTE §2`).
//!
//! Aggregates the onboard Gossamer I/O subsystems behind a single 512 KiB PCI Memory `BAR0`
//! (typically mapped at `0xF300_0000` by Open Firmware on slot `00:10.0`):
//!
//! - `0x00010..=0x0002F`: 64-line interrupt controller ([`HeathrowIrq`])
//! - `0x00034..=0x0003F`: Media Bay Control (`MBCR`), Feature Control (`FCR`), and `Aux FCR`
//! - `0x12000..=0x12FFF`: `Z85C30` ESCC legacy 68k-compatible alias (`+0` B ctrl, `+2` A ctrl,
//!   `+4` B data, `+6` A data)
//! - `0x13000..=0x13FFF`: `Z85C30` ESCC `MacRISC` 16-byte stride (`+0x00` B ctrl, `+0x10` B data,
//!   `+0x20` A ctrl, `+0x30` A data)
//! - `0x16000..=0x17FFF`: `VIA1` + Apple `Cuda` ([`ViaCuda`]) with 512-byte register stride
//! - `0x60000..=0x7FFFF`: 8 KiB strided NVRAM ([`HeathrowNvram`])
//!
//! # Unimplemented Hardware Scope
//!
//! The following internal Heathrow functional blocks currently decode as zero-returning stubs
//! (writes ignored) so firmware device probing completes without bus faults:
//!
//! - **`DBDMA` channels** (`0x08000..=0x08FFF`): 16 descriptor-based DMA channel engines.
//! - **`MESH` SCSI controller** (`0x10000..=0x10FFF`): 8-bit `NCR53C94`-lineage SCSI cell.
//! - **`BMAC` Ethernet controller** (`0x11000..=0x11FFF`): 10Base-T Ethernet MAC and PHY.
//! - **`Screamer` / `AWACS` audio interface** (`0x14000..=0x14FFF`): Sound codec control and
//!   audio `DMA` are unimplemented; `0x14020` (`CODEC_STATUS`) temporarily returns `VALID` +
//!   `Screamer` Rev 3 (`0x0040_3000`) so firmware audio probing does not spin on a missing codec.
//! - **`SWIM3` floppy controller** (`0x15000..=0x15FFF`): Internal floppy drive interface.
//! - **Internal `ATA`/`IDE` controllers** (`0x20000..=0x21FFF`): `IDE0` and `IDE1` task files.
//! - **Clock gating side effects of `FCR`**: `MBCR`, `FCR`, and `Aux FCR` retain written values
//!   for readback without gating clocks or holding sub-cells in reset.

use std::sync::{Arc, Mutex};

use rustyppc_core::bus::{BusFault, BusResult};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::adb::AdbBus;
use crate::i2c::I2cBus;
use crate::irq::heathrow::{HeathrowIrq, line};
use crate::macio::nvram::{HeathrowNvram, NVRAM_WINDOW_SIZE};
use crate::pci::{BarKind, BarSpec, PciAddress, PciConfigSpace, PciDevice, PciHeaderInit};
use crate::pmu::PowerSink;
use crate::pmu::cuda::{DEFAULT_RTC_MAC_SECS, PRAM_SIZE, ViaCuda};
use crate::serial::z8530::{Channel, Z8530};
use crate::serial::{NullSerial, SerialBackend};

/// Standard PCI slot for Apple Heathrow on Gossamer (`00:10.0`).
pub const HEATHROW_PCI_ADDR: PciAddress = PciAddress {
    bus: 0,
    device: 16,
    function: 0,
};

/// Size of Heathrow's PCI `BAR0` MMIO window (512 KiB).
pub const HEATHROW_BAR0_SIZE: u32 = 0x0008_0000;

/// Relative `BAR0` sub-window offsets inside Apple Heathrow.
pub mod offset {
    pub const IRQ_START: u64 = 0x0_0010;
    pub const IRQ_END: u64 = 0x0_002F;
    pub const MBCR: u64 = 0x0_0034;
    pub const FCR: u64 = 0x0_0038;
    pub const AUX_FCR: u64 = 0x0_003C;
    pub const ESCC_LEGACY_START: u64 = 0x1_2000;
    pub const ESCC_LEGACY_END: u64 = 0x1_2FFF;
    pub const ESCC_START: u64 = 0x1_3000;
    pub const ESCC_END: u64 = 0x1_3FFF;
    pub const VIA1_START: u64 = 0x1_6000;
    pub const VIA1_END: u64 = 0x1_7FFF;
    pub const NVRAM_START: u64 = 0x6_0000;
    pub const NVRAM_END: u64 = 0x7_FFFF;
}

/// Initialization parameters for constructing a [`Heathrow`] ASIC instance.
pub struct HeathrowConfig {
    pub irq: Arc<HeathrowIrq>,
    pub serial_a: Box<dyn SerialBackend>,
    pub serial_b: Box<dyn SerialBackend>,
    pub power_sink: Option<Arc<dyn PowerSink>>,
    pub initial_rtc_mac_secs: u32,
    pub initial_nvram: Option<Vec<u8>>,
    pub initial_pram: Option<Vec<u8>>,
    pub i2c_bus: I2cBus,
    pub adb_bus: Arc<Mutex<AdbBus>>,
    pub trace: Arc<dyn TraceSink>,
}

impl HeathrowConfig {
    /// Builds a minimal configuration with unconnected serial ports and default RTC/NVRAM.
    pub fn minimal(irq: Arc<HeathrowIrq>) -> Self {
        Self {
            irq,
            serial_a: Box::new(NullSerial),
            serial_b: Box::new(NullSerial),
            power_sink: None,
            initial_rtc_mac_secs: DEFAULT_RTC_MAC_SECS,
            initial_nvram: None,
            initial_pram: None,
            i2c_bus: I2cBus::new(),
            adb_bus: Arc::new(Mutex::new(AdbBus::new())),
            trace: Arc::new(NullTrace),
        }
    }
}

/// Apple Heathrow (`0x106B:0x0010`) Mac I/O PCI device.
pub struct Heathrow {
    config: PciConfigSpace,
    now: VirtTime,
    mbcr: u32,
    fcr: u32,
    aux_fcr: u32,
    irq: Arc<HeathrowIrq>,
    scc: Z8530,
    via_cuda: ViaCuda,
    nvram: Arc<Mutex<HeathrowNvram>>,
    trace: Arc<dyn TraceSink>,
}

impl Heathrow {
    pub fn new(cfg: HeathrowConfig) -> Self {
        let header = PciHeaderInit {
            vendor_id: 0x106B,
            device_id: 0x0010,
            revision_id: 0x01,
            prog_if: 0x00,
            subclass: 0x00,
            class_code: 0xFF,
            header_type: 0x00,
            subsystem_vendor_id: 0x0000,
            subsystem_id: 0x0000,
            interrupt_pin: 0x00,
        };
        let bars = [BarSpec {
            index: 0,
            kind: BarKind::Memory32 {
                prefetchable: false,
            },
            size: HEATHROW_BAR0_SIZE,
        }];
        let config = PciConfigSpace::new(header, &bars, None);

        let scc_irq: Arc<dyn rustyppc_core::irq::IrqSink> = cfg.irq.clone();
        let via_irq: Arc<dyn rustyppc_core::irq::IrqSink> = cfg.irq.clone();
        let mut scc = Z8530::new(
            cfg.serial_a,
            cfg.serial_b,
            Some(scc_irq),
            line::SCC_A,
            line::SCC_B,
        );
        scc.set_trace(Arc::clone(&cfg.trace));
        let mut via_cuda = ViaCuda::with_buses(
            Some(via_irq),
            line::VIA_CUDA,
            cfg.power_sink,
            cfg.initial_rtc_mac_secs,
            cfg.i2c_bus,
            cfg.adb_bus,
            cfg.initial_pram.as_deref(),
        );
        via_cuda.set_trace(Arc::clone(&cfg.trace));
        let nvram = Arc::new(Mutex::new(match cfg.initial_nvram {
            Some(bytes) => HeathrowNvram::from_bytes(&bytes),
            None => HeathrowNvram::new(),
        }));

        Self {
            config,
            now: VirtTime::ZERO,
            mbcr: 0,
            fcr: 0,
            aux_fcr: 0,
            irq: cfg.irq,
            scc,
            via_cuda,
            nvram,
            trace: cfg.trace,
        }
    }

    pub fn irq(&self) -> &Arc<HeathrowIrq> {
        &self.irq
    }

    pub fn scc(&self) -> &Z8530 {
        &self.scc
    }

    pub fn scc_mut(&mut self) -> &mut Z8530 {
        &mut self.scc
    }

    pub fn via_cuda(&self) -> &ViaCuda {
        &self.via_cuda
    }

    pub fn via_cuda_mut(&mut self) -> &mut ViaCuda {
        &mut self.via_cuda
    }

    pub fn nvram_handle(&self) -> Arc<Mutex<HeathrowNvram>> {
        Arc::clone(&self.nvram)
    }

    pub fn pram_handle(&self) -> Arc<Mutex<[u8; PRAM_SIZE]>> {
        self.via_cuda.pram_handle()
    }

    pub fn adb_bus(&self) -> &Arc<Mutex<AdbBus>> {
        self.via_cuda.adb_bus()
    }

    pub fn fcr(&self) -> u32 {
        self.fcr
    }

    fn read_escc(&mut self, channel: Channel, is_data: bool) -> u64 {
        let byte = if is_data {
            self.scc.read_data(channel)
        } else {
            self.scc.read_control(channel)
        };
        u64::from(byte)
    }

    fn write_escc(&mut self, channel: Channel, is_data: bool, value: u64) {
        let byte = value as u8;
        if is_data {
            self.scc.write_data(channel, byte);
        } else {
            self.scc.write_control(channel, byte);
        }
    }
}

fn decode_escc_legacy(rel: u64) -> (Channel, bool) {
    match rel & 0x06 {
        0x0 => (Channel::B, false),
        0x2 => (Channel::A, false),
        0x4 => (Channel::B, true),
        _ => (Channel::A, true),
    }
}

fn decode_escc_macrisc(rel: u64) -> (Channel, bool) {
    match (rel >> 4) & 0x03 {
        0x0 => (Channel::B, false),
        0x1 => (Channel::B, true),
        0x2 => (Channel::A, false),
        _ => (Channel::A, true),
    }
}

fn read_le_word(word: u32, offset: u64, size: AccessSize) -> BusResult<u64> {
    let lane = (offset & 3) as u32;
    let bytes = size.byte_len() as u32;
    if lane + bytes > 4 {
        return Err(BusFault::TransferError);
    }
    Ok(u64::from(word >> (lane * 8)) & size.mask())
}

fn write_le_word(word: &mut u32, offset: u64, size: AccessSize, value: u64) -> BusResult<()> {
    let lane = (offset & 3) as u32;
    let bytes = size.byte_len() as u32;
    if lane + bytes > 4 {
        return Err(BusFault::TransferError);
    }
    let shift = lane * 8;
    let mask = (size.mask() as u32) << shift;
    *word = (*word & !mask) | (((value as u32) << shift) & mask);
    Ok(())
}

impl PciDevice for Heathrow {
    fn config(&self) -> &PciConfigSpace {
        &self.config
    }

    fn config_mut(&mut self) -> &mut PciConfigSpace {
        &mut self.config
    }

    fn read_bar(&mut self, bar_index: u8, offset: u64, size: AccessSize) -> BusResult<u64> {
        if bar_index != 0 || offset >= u64::from(HEATHROW_BAR0_SIZE) {
            return Err(BusFault::Unmapped);
        }

        match offset {
            offset::IRQ_START..=offset::IRQ_END => self.irq.read_reg(offset, size),
            0x0_0034..=0x0_0037 => read_le_word(self.mbcr, offset, size),
            0x0_0038..=0x0_003B => read_le_word(self.fcr, offset, size),
            0x0_003C..=0x0_003F => read_le_word(self.aux_fcr, offset, size),
            offset::ESCC_LEGACY_START..=offset::ESCC_LEGACY_END => {
                let (ch, is_data) = decode_escc_legacy(offset - offset::ESCC_LEGACY_START);
                Ok(self.read_escc(ch, is_data))
            }
            offset::ESCC_START..=offset::ESCC_END => {
                let (ch, is_data) = decode_escc_macrisc(offset - offset::ESCC_START);
                Ok(self.read_escc(ch, is_data))
            }
            offset::VIA1_START..=offset::VIA1_END => {
                let reg_idx = (((offset - offset::VIA1_START) >> 9) & 0x0F) as u8;
                Ok(u64::from(self.via_cuda.read_reg(reg_idx, self.now)))
            }
            // TODO: Replace this minimal stub with the full `Screamer` / `AWACS` audio codec model
            // (`G3DEVNOTE §2`). Reports `VALID` (bit 22) + `Screamer` Rev 3 (`0x3000`) on
            // `CODEC_STATUS` so firmware codec readiness polling completes cleanly.
            0x1_4020..=0x1_4023 => read_le_word(0x0040_3000, offset, size),
            offset::NVRAM_START..=offset::NVRAM_END => {
                let rel = offset - offset::NVRAM_START;
                debug_assert!(rel < NVRAM_WINDOW_SIZE);
                self.nvram.lock().unwrap().read_mmio(rel, size)
            }
            _ => Ok(0),
        }
    }

    fn write_bar(
        &mut self,
        bar_index: u8,
        offset: u64,
        size: AccessSize,
        value: u64,
    ) -> BusResult<()> {
        if bar_index != 0 || offset >= u64::from(HEATHROW_BAR0_SIZE) {
            return Err(BusFault::Unmapped);
        }

        match offset {
            offset::IRQ_START..=offset::IRQ_END => self.irq.write_reg(offset, size, value),
            0x0_0034..=0x0_0037 => {
                let prev = self.mbcr;
                write_le_word(&mut self.mbcr, offset, size, value)?;
                if self.mbcr != prev
                    && self
                        .trace
                        .is_enabled(TraceSubsystem::MACIO, TraceLevel::Info)
                {
                    self.trace.record(
                        self.now,
                        None,
                        TraceSubsystem::MACIO,
                        TraceLevel::Info,
                        TraceKind::Text(format!(
                            "Heathrow MBCR {prev:#010X} -> {:#010X}",
                            self.mbcr
                        )),
                    );
                }
                Ok(())
            }
            0x0_0038..=0x0_003B => {
                let prev = self.fcr;
                write_le_word(&mut self.fcr, offset, size, value)?;
                if self.fcr != prev
                    && self
                        .trace
                        .is_enabled(TraceSubsystem::MACIO, TraceLevel::Info)
                {
                    self.trace.record(
                        self.now,
                        None,
                        TraceSubsystem::MACIO,
                        TraceLevel::Info,
                        TraceKind::Text(format!("Heathrow FCR {prev:#010X} -> {:#010X}", self.fcr)),
                    );
                }
                Ok(())
            }
            0x0_003C..=0x0_003F => {
                let prev = self.aux_fcr;
                write_le_word(&mut self.aux_fcr, offset, size, value)?;
                if self.aux_fcr != prev
                    && self
                        .trace
                        .is_enabled(TraceSubsystem::MACIO, TraceLevel::Info)
                {
                    self.trace.record(
                        self.now,
                        None,
                        TraceSubsystem::MACIO,
                        TraceLevel::Info,
                        TraceKind::Text(format!(
                            "Heathrow AUX_FCR {prev:#010X} -> {:#010X}",
                            self.aux_fcr
                        )),
                    );
                }
                Ok(())
            }
            offset::ESCC_LEGACY_START..=offset::ESCC_LEGACY_END => {
                let (ch, is_data) = decode_escc_legacy(offset - offset::ESCC_LEGACY_START);
                self.write_escc(ch, is_data, value);
                Ok(())
            }
            offset::ESCC_START..=offset::ESCC_END => {
                let (ch, is_data) = decode_escc_macrisc(offset - offset::ESCC_START);
                self.write_escc(ch, is_data, value);
                Ok(())
            }
            offset::VIA1_START..=offset::VIA1_END => {
                let reg_idx = (((offset - offset::VIA1_START) >> 9) & 0x0F) as u8;
                self.via_cuda.write_reg(reg_idx, value as u8, self.now);
                Ok(())
            }
            offset::NVRAM_START..=offset::NVRAM_END => {
                let rel = offset - offset::NVRAM_START;
                debug_assert!(rel < NVRAM_WINDOW_SIZE);
                self.nvram.lock().unwrap().write_mmio(rel, size, value)
            }
            _ => Ok(()),
        }
    }

    fn reset(&mut self, hard: bool) {
        self.config.reset();
        if hard {
            self.now = VirtTime::ZERO;
        }
        self.mbcr = 0;
        self.fcr = 0;
        self.aux_fcr = 0;
        self.irq.reset_shared();
        self.scc.reset();
        self.via_cuda.reset(self.now);
    }

    fn tick(&mut self, now: VirtTime) {
        self.now = now;
        self.scc.set_now(now);
        self.via_cuda.tick(now);
        self.scc.poll_rx();
    }

    fn next_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        self.via_cuda.next_deadline(now)
    }
}

impl Snapshotable for Heathrow {
    fn snapshot_id(&self) -> &'static str {
        "macio.heathrow"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.config.snapshot_version())?;
        self.config.save_state(writer)?;
        writer.write_u64(self.now.as_nanos())?;
        writer.write_u32(self.mbcr)?;
        writer.write_u32(self.fcr)?;
        writer.write_u32(self.aux_fcr)?;
        writer.write_u32(self.irq.snapshot_version())?;
        self.irq.save_state(writer)?;
        writer.write_u32(self.scc.snapshot_version())?;
        self.scc.save_state(writer)?;
        writer.write_u32(self.via_cuda.snapshot_version())?;
        self.via_cuda.save_state(writer)?;
        let nvram = self.nvram.lock().unwrap();
        writer.write_u32(nvram.snapshot_version())?;
        nvram.save_state(writer)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        let cfg_ver = reader.read_u32()?;
        self.config.load_state(cfg_ver, reader)?;
        self.now = VirtTime::from_nanos(reader.read_u64()?);
        self.mbcr = reader.read_u32()?;
        self.fcr = reader.read_u32()?;
        self.aux_fcr = reader.read_u32()?;
        let irq_ver = reader.read_u32()?;
        self.irq.load_state_shared(irq_ver, reader)?;
        let scc_ver = reader.read_u32()?;
        self.scc.load_state(scc_ver, reader)?;
        let via_ver = reader.read_u32()?;
        self.via_cuda.load_state(via_ver, reader)?;
        let nvram_ver = reader.read_u32()?;
        self.nvram.lock().unwrap().load_state(nvram_ver, reader)
    }
}
