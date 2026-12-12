//! Apple Heathrow Mac I/O ASIC (`0x106B:0x0010`, `G3DEVNOTE §2`).
//!
//! Aggregates the onboard Gossamer I/O subsystems behind a single 512 KiB PCI Memory `BAR0`
//! (typically mapped at `0xF300_0000` by Open Firmware on slot `00:10.0`):
//!
//! - `0x00010..=0x0002F`: 64-line interrupt controller ([`HeathrowIrq`])
//! - `0x00034..=0x0003F`: Media Bay Control (`MBCR`), Feature Control (`FCR`), and `Aux FCR`
//! - `0x08000..=0x08FFF`: 16-channel `DBDMA` controller ([`DbdmaController`], `0x100`-byte stride)
//! - `0x10000..=0x10FFF`: `MESH` 8-bit SCSI controller ([`MeshScsi`], `IRQ 12`, `DBDMA` Ch 0)
//! - `0x11000..=0x11FFF`: `BMAC` 10Base-T Ethernet MAC ([`BMac`], `IRQ 42`, `DBDMA` Ch 2/3)
//! - `0x12000..=0x12FFF`: `Z85C30` ESCC legacy 68k-compatible alias (`+0` B ctrl, `+2` A ctrl,
//!   `+4` B data, `+6` A data)
//! - `0x13000..=0x13FFF`: `Z85C30` ESCC `MacRISC` 16-byte stride (`+0x00` B ctrl, `+0x10` B data,
//!   `+0x20` A ctrl, `+0x30` A data)
//! - `0x14000..=0x14FFF`: `DAVBus` serial audio interface ([`DavBusController`], `IRQ 17`, `DBDMA` Ch 8/9)
//! - `0x15000..=0x15FFF`: `SWIM3` 1.44 MB MFM floppy controller ([`Swim3`], `IRQ 19`, `DBDMA` Ch 1)
//! - `0x16000..=0x17FFF`: `VIA1` + Apple `Cuda` ([`ViaCuda`]) with 512-byte register stride
//! - `0x19000..=0x19FFF`: `ENET_ROM` 16-byte-strided bit-reversed station MAC address ROM
//! - `0x20000..=0x20FFF`: Internal `IDE0` channel ([`AppleIdeChannel`], `IRQ 13`, `DBDMA` Ch 11)
//! - `0x21000..=0x21FFF`: Internal `IDE1` channel ([`AppleIdeChannel`], `IRQ 14`, `DBDMA` Ch 12)
//! - `0x60000..=0x7FFFF`: 8 KiB strided NVRAM ([`HeathrowNvram`])
//!
//! # Unimplemented Hardware Scope
//!
//! - **Clock gating side effects of `FCR`**: `MBCR`, `FCR`, and `Aux FCR` retain written values
//!   for readback without gating clocks or holding sub-cells in reset.

use std::sync::{Arc, Mutex};

use rustyppc_core::bus::{BusFault, BusResult, DmaBus};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::adb::AdbBus;
use crate::audio::davbus::{AUDIO_CHUNK_BYTES, DavBusCodec, DavBusController, DavBusMmioWindow};
use crate::dma::dbdma::{
    DbdmaChannel, DbdmaController, DbdmaStreamResult, DbdmaTarget, NullDbdmaTarget,
    status as dma_status,
};
use crate::i2c::I2cBus;
use crate::irq::heathrow::{HeathrowIrq, line};
use crate::macio::nvram::{HeathrowNvram, NVRAM_WINDOW_SIZE};
use crate::net::bmac::{BMAC_TX_LATENCY_NS, BMac, BMacConfig, DEFAULT_MAC_ADDRESS};
use crate::net::{NetBackend, NullNet};
use crate::pci::{BarKind, BarSpec, PciAddress, PciConfigSpace, PciDevice, PciHeaderInit};
use crate::pmu::PowerSink;
use crate::pmu::cuda::{DEFAULT_RTC_MAC_SECS, PRAM_SIZE, ViaCuda};
use crate::serial::z8530::{Channel, Z8530};
use crate::serial::{NullSerial, SerialBackend};
use crate::storage::BlockBackend;
use crate::storage::apple_ide::{AppleIdeChannel, IDE_CMD_LATENCY_NS, IdeDevice};
use crate::storage::mesh::MeshScsi;
use crate::storage::scsi::{SCSI_MAX_TARGETS, ScsiDevice};
use crate::storage::swim3::{SWIM3_DMA_LATENCY_NS, Swim3};

/// Virtual-time delay (20 µs) between arming MESH DBDMA Ch 0 and executing its descriptor ring.
const MESH_DMA_LATENCY_NS: u64 = 20_000;

/// Read-only Heathrow `MBCR` Media Bay ID nibble mask (bits `15:12` of little-endian `MBCR`).
const MBCR_ID_MASK_LE: u32 = 0x0000_F000;
/// Default desktop Gossamer `MBCR` strap (`MB_ID = 0x7`, no media bay module present).
const DEFAULT_MBCR_LE: u32 = 0x0000_7000;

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
    pub const DBDMA_START: u64 = 0x0_8000;
    pub const DBDMA_END: u64 = 0x0_8FFF;
    pub const MESH_START: u64 = 0x1_0000;
    pub const MESH_END: u64 = 0x1_0FFF;
    pub const BMAC_START: u64 = 0x1_1000;
    pub const BMAC_END: u64 = 0x1_1FFF;
    pub const ESCC_LEGACY_START: u64 = 0x1_2000;
    pub const ESCC_LEGACY_END: u64 = 0x1_2FFF;
    pub const ESCC_START: u64 = 0x1_3000;
    pub const ESCC_END: u64 = 0x1_3FFF;
    pub const AUDIO_START: u64 = 0x1_4000;
    pub const AUDIO_END: u64 = 0x1_4FFF;
    pub const SWIM3_START: u64 = 0x1_5000;
    pub const SWIM3_END: u64 = 0x1_5FFF;
    pub const VIA1_START: u64 = 0x1_6000;
    pub const VIA1_END: u64 = 0x1_7FFF;
    pub const ENET_ROM_START: u64 = 0x1_9000;
    pub const ENET_ROM_END: u64 = 0x1_9FFF;
    pub const IDE0_START: u64 = 0x2_0000;
    pub const IDE0_END: u64 = 0x2_0FFF;
    pub const IDE1_START: u64 = 0x2_1000;
    pub const IDE1_END: u64 = 0x2_1FFF;
    pub const NVRAM_START: u64 = 0x6_0000;
    pub const NVRAM_END: u64 = 0x7_FFFF;
}

/// Heathrow 16-channel `DBDMA` slot indices (`0x08000 + index * 0x100`).
pub mod dbdma_channel {
    pub const MESH_SCSI: usize = 0;
    pub const SWIM3: usize = 1;
    pub const BMAC_TX: usize = 2;
    pub const BMAC_RX: usize = 3;
    pub const SCC_A_TX: usize = 4;
    pub const SCC_A_RX: usize = 5;
    pub const SCC_B_TX: usize = 6;
    pub const SCC_B_RX: usize = 7;
    pub const AUDIO_OUT: usize = 8;
    pub const AUDIO_IN: usize = 9;
    pub const IDE0: usize = 11;
    pub const IDE1: usize = 12;
}

/// Heathrow `DBDMA` channel -> Heathrow IRQ line assignment table (16 channels).
const HEATHROW_DBDMA_IRQS: [IrqId; 16] = [
    IrqId(0),  // Ch 0: MESH SCSI
    IrqId(1),  // Ch 1: SWIM3 Floppy
    IrqId(32), // Ch 2: BMAC TX
    IrqId(33), // Ch 3: BMAC RX
    IrqId(4),  // Ch 4: SCC-A TX
    IrqId(5),  // Ch 5: SCC-A RX
    IrqId(6),  // Ch 6: SCC-B TX
    IrqId(7),  // Ch 7: SCC-B RX
    IrqId(8),  // Ch 8: Audio Out
    IrqId(9),  // Ch 9: Audio In
    IrqId(10), // Ch 10: Reserved
    IrqId(2),  // Ch 11: IDE0 (0x08B00)
    IrqId(3),  // Ch 12: IDE1 (0x08C00)
    IrqId(11), // Ch 13: Reserved
    IrqId(11), // Ch 14: Reserved
    IrqId(11), // Ch 15: Reserved
];

/// Initialization parameters for constructing a [`Heathrow`] ASIC instance.
pub struct HeathrowConfig {
    pub irq: Arc<HeathrowIrq>,
    pub dma: Option<Arc<dyn DmaBus>>,
    pub serial_a: Box<dyn SerialBackend>,
    pub serial_b: Box<dyn SerialBackend>,
    pub power_sink: Option<Arc<dyn PowerSink>>,
    pub initial_rtc_mac_secs: u32,
    pub initial_nvram: Option<Vec<u8>>,
    pub initial_pram: Option<Vec<u8>>,
    pub i2c_bus: I2cBus,
    pub adb_bus: Arc<Mutex<AdbBus>>,
    pub ide0_drives: [Option<IdeDevice>; 2],
    pub ide1_drives: [Option<IdeDevice>; 2],
    pub scsi_targets: [Option<ScsiDevice>; SCSI_MAX_TARGETS],
    pub floppy_media: Option<Box<dyn BlockBackend>>,
    pub davbus_codec: Option<Box<dyn DavBusCodec>>,
    pub net_backend: Box<dyn NetBackend>,
    pub mac_address: [u8; 6],
    pub trace: Arc<dyn TraceSink>,
}

impl HeathrowConfig {
    /// Builds a minimal configuration with unconnected serial ports, no drives, and default RTC/NVRAM.
    pub fn minimal(irq: Arc<HeathrowIrq>) -> Self {
        Self {
            irq,
            dma: None,
            serial_a: Box::new(NullSerial),
            serial_b: Box::new(NullSerial),
            power_sink: None,
            initial_rtc_mac_secs: DEFAULT_RTC_MAC_SECS,
            initial_nvram: None,
            initial_pram: None,
            i2c_bus: I2cBus::new(),
            adb_bus: Arc::new(Mutex::new(AdbBus::new())),
            ide0_drives: [None, None],
            ide1_drives: [None, None],
            scsi_targets: std::array::from_fn(|_| None),
            floppy_media: None,
            davbus_codec: None,
            net_backend: Box::new(NullNet),
            mac_address: DEFAULT_MAC_ADDRESS,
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
    dma: Option<Arc<dyn DmaBus>>,
    dbdma: DbdmaController,
    mesh: Arc<Mutex<MeshScsi>>,
    mesh_dma_deadline: Option<VirtTime>,
    bmac: Arc<Mutex<BMac>>,
    bmac_tx_dma_deadline: Option<VirtTime>,
    scc: Z8530,
    audio: DavBusController,
    audio_dma_deadline: [Option<VirtTime>; 2],
    swim3: Arc<Mutex<Swim3>>,
    swim3_dma_deadline: Option<VirtTime>,
    via_cuda: ViaCuda,
    ide0: Arc<Mutex<AppleIdeChannel>>,
    ide1: Arc<Mutex<AppleIdeChannel>>,
    ide_dma_deadline: [Option<VirtTime>; 2],
    nvram: Arc<Mutex<HeathrowNvram>>,
    deadline_dirty: bool,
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

        let irq_sink: Arc<dyn IrqSink> = cfg.irq.clone();
        let dbdma_channels = HEATHROW_DBDMA_IRQS
            .iter()
            .enumerate()
            .map(|(idx, &irq_id)| DbdmaChannel::new(idx as u8, Some(Arc::clone(&irq_sink)), irq_id))
            .collect();
        let mut dbdma = DbdmaController::with_channels(dbdma_channels);
        dbdma.set_trace(Arc::clone(&cfg.trace));

        let mut scc = Z8530::new(
            cfg.serial_a,
            cfg.serial_b,
            Some(Arc::clone(&irq_sink)),
            line::SCC_A,
            line::SCC_B,
        );
        scc.set_trace(Arc::clone(&cfg.trace));
        let mut via_cuda = ViaCuda::with_buses(
            Some(Arc::clone(&irq_sink)),
            line::VIA_CUDA,
            cfg.power_sink,
            cfg.initial_rtc_mac_secs,
            cfg.i2c_bus,
            cfg.adb_bus,
            cfg.initial_pram.as_deref(),
        );
        via_cuda.set_trace(Arc::clone(&cfg.trace));

        let mesh = Arc::new(Mutex::new(MeshScsi::new(
            cfg.scsi_targets,
            line::MESH_SCSI,
            Arc::clone(&irq_sink),
            Arc::clone(&cfg.trace),
        )));
        let bmac = Arc::new(Mutex::new(BMac::new(BMacConfig {
            irq: Arc::clone(&irq_sink),
            irq_line: line::BMAC,
            mac_address: cfg.mac_address,
            backend: cfg.net_backend,
            trace: Arc::clone(&cfg.trace),
        })));
        let mut audio =
            DavBusController::new(Some(Arc::clone(&irq_sink)), line::AUDIO, cfg.davbus_codec);
        audio.set_trace(Arc::clone(&cfg.trace));
        let swim3 = Arc::new(Mutex::new(Swim3::new(
            cfg.floppy_media,
            line::SWIM3,
            Arc::clone(&irq_sink),
            Arc::clone(&cfg.trace),
        )));
        let mut ide0 =
            AppleIdeChannel::new(0, cfg.ide0_drives, Some(Arc::clone(&irq_sink)), line::IDE0);
        ide0.set_trace(Arc::clone(&cfg.trace));
        let mut ide1 = AppleIdeChannel::new(1, cfg.ide1_drives, Some(irq_sink), line::IDE1);
        ide1.set_trace(Arc::clone(&cfg.trace));

        let nvram = Arc::new(Mutex::new(match cfg.initial_nvram {
            Some(bytes) => HeathrowNvram::from_bytes(&bytes),
            None => HeathrowNvram::new(),
        }));

        Self {
            config,
            now: VirtTime::ZERO,
            mbcr: DEFAULT_MBCR_LE,
            fcr: 0,
            aux_fcr: 0,
            irq: cfg.irq,
            dma: cfg.dma,
            dbdma,
            mesh,
            mesh_dma_deadline: None,
            bmac,
            bmac_tx_dma_deadline: None,
            scc,
            audio,
            audio_dma_deadline: [None, None],
            swim3,
            swim3_dma_deadline: None,
            via_cuda,
            ide0: Arc::new(Mutex::new(ide0)),
            ide1: Arc::new(Mutex::new(ide1)),
            ide_dma_deadline: [None, None],
            nvram,
            deadline_dirty: false,
            trace: cfg.trace,
        }
    }

    pub fn irq(&self) -> &Arc<HeathrowIrq> {
        &self.irq
    }

    pub fn dbdma(&self) -> &DbdmaController {
        &self.dbdma
    }

    pub fn dbdma_mut(&mut self) -> &mut DbdmaController {
        &mut self.dbdma
    }

    pub fn ide_channel(&self, bus_id: usize) -> Option<Arc<Mutex<AppleIdeChannel>>> {
        match bus_id {
            0 => Some(Arc::clone(&self.ide0)),
            1 => Some(Arc::clone(&self.ide1)),
            _ => None,
        }
    }

    pub fn bmac_handle(&self) -> Arc<Mutex<BMac>> {
        Arc::clone(&self.bmac)
    }

    pub fn mesh_handle(&self) -> Arc<Mutex<MeshScsi>> {
        Arc::clone(&self.mesh)
    }

    pub fn swim3_handle(&self) -> Arc<Mutex<Swim3>> {
        Arc::clone(&self.swim3)
    }

    fn is_audio_channel_runnable(&self, channel_idx: usize) -> bool {
        let Some(ch) = self.dbdma.channel(channel_idx) else {
            return false;
        };
        let st = ch.status();
        (st & dma_status::RUN) != 0
            && (st & (dma_status::DEAD | dma_status::PAUSE)) == 0
            && (st & (dma_status::ACTIVE | dma_status::WAKE)) != 0
    }

    fn sync_audio_dma_schedule(&mut self, slot: usize, channel_idx: usize) {
        if self.is_audio_channel_runnable(channel_idx) {
            if self.audio_dma_deadline[slot].is_none() {
                self.audio_dma_deadline[slot] =
                    Some(self.now.saturating_add(self.audio.chunk_period_ns()));
            }
        } else {
            self.audio_dma_deadline[slot] = None;
            if slot == 0 {
                self.audio.flush_playback_carry();
            }
        }
    }

    fn step_dbdma_channel(&mut self, channel_idx: usize) {
        let Some(ref dma) = self.dma else {
            return;
        };
        let bar0_base = self.config.read(0x10, AccessSize::U32) & !0x0F;
        let Some(ch) = self.dbdma.channel_mut(channel_idx) else {
            return;
        };
        let deferred = match channel_idx {
            dbdma_channel::MESH_SCSI => {
                let mut mesh = self.mesh.lock().unwrap();
                let mut target = MeshDbdmaTarget {
                    mesh: &mut mesh,
                    bar0_base,
                    now: self.now,
                    deferred_mmio_writes: Vec::new(),
                };
                ch.step(dma.as_ref(), &mut target, self.now);
                target.deferred_mmio_writes
            }
            dbdma_channel::SWIM3 => {
                let mut target = self.swim3.lock().unwrap();
                ch.step(dma.as_ref(), &mut *target, self.now);
                Vec::new()
            }
            dbdma_channel::BMAC_TX => {
                let mut bmac = self.bmac.lock().unwrap();
                let mut target = BMacDbdmaTarget {
                    bmac: &mut bmac,
                    dir: BMacDbdmaDir::Tx,
                    bar0_base,
                    now: self.now,
                    deferred_mmio_writes: Vec::new(),
                };
                ch.step(dma.as_ref(), &mut target, self.now);
                target.deferred_mmio_writes
            }
            dbdma_channel::BMAC_RX => {
                let mut bmac = self.bmac.lock().unwrap();
                let mut target = BMacDbdmaTarget {
                    bmac: &mut bmac,
                    dir: BMacDbdmaDir::Rx,
                    bar0_base,
                    now: self.now,
                    deferred_mmio_writes: Vec::new(),
                };
                ch.step(dma.as_ref(), &mut target, self.now);
                target.deferred_mmio_writes
            }
            dbdma_channel::AUDIO_OUT => {
                let window = DavBusMmioWindow {
                    macio_base: bar0_base,
                    macio_len: HEATHROW_BAR0_SIZE,
                    davbus_offset: offset::AUDIO_START as u32,
                    davbus_len: (offset::AUDIO_END - offset::AUDIO_START + 1) as u32,
                };
                let mut target = self.audio.playback_target(AUDIO_CHUNK_BYTES, window);
                ch.step(dma.as_ref(), &mut target, self.now);
                target.finish()
            }
            dbdma_channel::AUDIO_IN => {
                let window = DavBusMmioWindow {
                    macio_base: bar0_base,
                    macio_len: HEATHROW_BAR0_SIZE,
                    davbus_offset: offset::AUDIO_START as u32,
                    davbus_len: (offset::AUDIO_END - offset::AUDIO_START + 1) as u32,
                };
                let mut target = self.audio.capture_target(AUDIO_CHUNK_BYTES, window);
                ch.step(dma.as_ref(), &mut target, self.now);
                target.finish()
            }
            dbdma_channel::IDE0 => {
                let mut target = self.ide0.lock().unwrap();
                ch.step(dma.as_ref(), &mut *target, self.now);
                Vec::new()
            }
            dbdma_channel::IDE1 => {
                let mut target = self.ide1.lock().unwrap();
                ch.step(dma.as_ref(), &mut *target, self.now);
                Vec::new()
            }
            _ => {
                let mut null = NullDbdmaTarget;
                ch.step(dma.as_ref(), &mut null, self.now);
                Vec::new()
            }
        };
        for (rel, size, value) in deferred {
            let _ = self.write_bar(0, rel, size, u64::from(value));
        }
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

/// Bridges `MESH` `DBDMA` Ch 0 stream transfers and Heathrow `BAR0` `LOAD_QUAD`/`STORE_QUAD`
/// register descriptors (used by `AppleMesh` to program MESH registers inline with DMA programs).
struct MeshDbdmaTarget<'a> {
    mesh: &'a mut MeshScsi,
    bar0_base: u32,
    now: VirtTime,
    deferred_mmio_writes: Vec<(u64, AccessSize, u32)>,
}

impl DbdmaTarget for MeshDbdmaTarget<'_> {
    fn dma_read(&mut self, key: u8, buf: &mut [u8], is_last: bool) -> DbdmaStreamResult {
        self.mesh.dma_read(key, buf, is_last)
    }

    fn dma_write(&mut self, key: u8, buf: &[u8], is_last: bool) -> DbdmaStreamResult {
        self.mesh.dma_write(key, buf, is_last)
    }

    fn reg_read(&mut self, addr: u32, _size: AccessSize) -> Option<u32> {
        let rel = u64::from(addr.checked_sub(self.bar0_base)?);
        if rel >= u64::from(HEATHROW_BAR0_SIZE) {
            return None;
        }
        if (offset::MESH_START..=offset::MESH_END).contains(&rel) {
            Some(self.mesh.read(rel - offset::MESH_START) as u32)
        } else {
            Some(0)
        }
    }

    fn reg_write(&mut self, addr: u32, size: AccessSize, value: u32) -> bool {
        let Some(rel) = addr.checked_sub(self.bar0_base).map(u64::from) else {
            return false;
        };
        if rel >= u64::from(HEATHROW_BAR0_SIZE) {
            return false;
        }
        if (offset::MESH_START..=offset::MESH_END).contains(&rel) {
            self.mesh
                .write(rel - offset::MESH_START, u64::from(value), self.now);
        } else {
            self.deferred_mmio_writes.push((rel, size, value));
        }
        true
    }
}

#[derive(Clone, Copy)]
enum BMacDbdmaDir {
    Tx,
    Rx,
}

/// Bridges `BMAC` `DBDMA` Ch 2/3 stream transfers and Heathrow `BAR0` `LOAD_QUAD`/`STORE_QUAD`
/// register descriptors (used by `AppleBMacEthernet` to read `BMAC` registers inline with TX/RX).
struct BMacDbdmaTarget<'a> {
    bmac: &'a mut BMac,
    dir: BMacDbdmaDir,
    bar0_base: u32,
    now: VirtTime,
    deferred_mmio_writes: Vec<(u64, AccessSize, u32)>,
}

impl DbdmaTarget for BMacDbdmaTarget<'_> {
    fn dma_read(&mut self, key: u8, buf: &mut [u8], is_last: bool) -> DbdmaStreamResult {
        match self.dir {
            BMacDbdmaDir::Tx => self
                .bmac
                .tx_dma_target(self.now)
                .dma_read(key, buf, is_last),
            BMacDbdmaDir::Rx => self
                .bmac
                .rx_dma_target(self.now)
                .dma_read(key, buf, is_last),
        }
    }

    fn dma_write(&mut self, key: u8, buf: &[u8], is_last: bool) -> DbdmaStreamResult {
        match self.dir {
            BMacDbdmaDir::Tx => self
                .bmac
                .tx_dma_target(self.now)
                .dma_write(key, buf, is_last),
            BMacDbdmaDir::Rx => self
                .bmac
                .rx_dma_target(self.now)
                .dma_write(key, buf, is_last),
        }
    }

    fn device_status_bits(&self) -> Option<(u8, u8)> {
        match self.dir {
            BMacDbdmaDir::Tx => Some(self.bmac.tx_dma_status_bits()),
            BMacDbdmaDir::Rx => None,
        }
    }

    fn reg_read(&mut self, addr: u32, size: AccessSize) -> Option<u32> {
        let rel = u64::from(addr.checked_sub(self.bar0_base)?);
        if rel >= u64::from(HEATHROW_BAR0_SIZE) {
            return None;
        }
        if (offset::BMAC_START..=offset::BMAC_END).contains(&rel) {
            self.bmac
                .read_reg(rel - offset::BMAC_START, size, self.now)
                .ok()
                .map(|v| v as u32)
        } else if (offset::ENET_ROM_START..=offset::ENET_ROM_END).contains(&rel) {
            Some(u32::from(
                self.bmac.read_enet_rom(rel - offset::ENET_ROM_START),
            ))
        } else {
            Some(0)
        }
    }

    fn reg_write(&mut self, addr: u32, size: AccessSize, value: u32) -> bool {
        let Some(rel) = addr.checked_sub(self.bar0_base).map(u64::from) else {
            return false;
        };
        if rel >= u64::from(HEATHROW_BAR0_SIZE) {
            return false;
        }
        if (offset::BMAC_START..=offset::BMAC_END).contains(&rel) {
            self.bmac
                .write_reg(rel - offset::BMAC_START, size, u64::from(value), self.now)
                .is_ok()
        } else {
            self.deferred_mmio_writes.push((rel, size, value));
            true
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
            offset::DBDMA_START..=offset::DBDMA_END => {
                self.dbdma.read(offset - offset::DBDMA_START, size)
            }
            offset::MESH_START..=offset::MESH_END => {
                Ok(self.mesh.lock().unwrap().read(offset - offset::MESH_START))
            }
            offset::BMAC_START..=offset::BMAC_END => {
                if self.bmac.lock().unwrap().poll_backend(self.now) {
                    self.step_dbdma_channel(dbdma_channel::BMAC_RX);
                }
                if self
                    .bmac
                    .lock()
                    .unwrap()
                    .next_rx_deadline(self.now)
                    .is_some()
                {
                    self.deadline_dirty = true;
                }
                self.bmac
                    .lock()
                    .unwrap()
                    .read_reg(offset - offset::BMAC_START, size, self.now)
            }
            offset::ENET_ROM_START..=offset::ENET_ROM_END => {
                let byte = self
                    .bmac
                    .lock()
                    .unwrap()
                    .read_enet_rom(offset - offset::ENET_ROM_START);
                Ok(u64::from(byte))
            }
            offset::ESCC_LEGACY_START..=offset::ESCC_LEGACY_END => {
                self.scc.poll_rx();
                let (ch, is_data) = decode_escc_legacy(offset - offset::ESCC_LEGACY_START);
                let val = self.read_escc(ch, is_data);
                if self.scc.next_rx_deadline(self.now).is_some() {
                    self.deadline_dirty = true;
                }
                Ok(val)
            }
            offset::ESCC_START..=offset::ESCC_END => {
                self.scc.poll_rx();
                let (ch, is_data) = decode_escc_macrisc(offset - offset::ESCC_START);
                let val = self.read_escc(ch, is_data);
                if self.scc.next_rx_deadline(self.now).is_some() {
                    self.deadline_dirty = true;
                }
                Ok(val)
            }
            offset::VIA1_START..=offset::VIA1_END => {
                self.via_cuda.tick(self.now);
                let reg_idx = (((offset - offset::VIA1_START) >> 9) & 0x0F) as u8;
                Ok(u64::from(self.via_cuda.read_reg(reg_idx, self.now)))
            }
            offset::IDE0_START..=offset::IDE0_END => {
                let rel = offset - offset::IDE0_START;
                let mut ide = self.ide0.lock().unwrap();
                let res = ide.read(rel, size, self.now);
                if rel < 4 && ide.next_deadline(self.now).is_some() {
                    self.deadline_dirty = true;
                }
                res
            }
            offset::IDE1_START..=offset::IDE1_END => {
                let rel = offset - offset::IDE1_START;
                let mut ide = self.ide1.lock().unwrap();
                let res = ide.read(rel, size, self.now);
                if rel < 4 && ide.next_deadline(self.now).is_some() {
                    self.deadline_dirty = true;
                }
                res
            }
            offset::AUDIO_START..=offset::AUDIO_END => {
                self.audio.read(offset - offset::AUDIO_START, size)
            }
            offset::SWIM3_START..=offset::SWIM3_END => Ok(u64::from(
                self.swim3
                    .lock()
                    .unwrap()
                    .read(offset - offset::SWIM3_START, self.now),
            )),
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
                self.mbcr = (self.mbcr & !MBCR_ID_MASK_LE) | DEFAULT_MBCR_LE;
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
            offset::DBDMA_START..=offset::DBDMA_END => {
                if let Some(ch_idx) = self
                    .dbdma
                    .write(offset - offset::DBDMA_START, size, value)?
                {
                    // Service synchronous FLUSH immediately on every channel so callers spinning
                    // on `(CHANNEL_STATUS & FLUSH) == 0` never hang when paused or between bursts.
                    if let Some(ch) = self.dbdma.channel_mut(ch_idx)
                        && (ch.status() & dma_status::FLUSH) != 0
                    {
                        if let Some(ref dma) = self.dma {
                            ch.flush(dma.as_ref());
                        } else {
                            let _ = ch.write_reg(
                                crate::dma::dbdma::reg::CHANNEL_CONTROL,
                                AccessSize::U32,
                                u64::from(dma_status::FLUSH) << 16,
                            );
                        }
                    }
                    match ch_idx {
                        dbdma_channel::BMAC_TX => {
                            if self.is_audio_channel_runnable(dbdma_channel::BMAC_TX) {
                                self.bmac_tx_dma_deadline =
                                    Some(self.now.saturating_add(BMAC_TX_LATENCY_NS));
                            } else {
                                self.bmac_tx_dma_deadline = None;
                            }
                        }
                        dbdma_channel::BMAC_RX => {
                            if self.bmac.lock().unwrap().poll_backend(self.now) {
                                self.step_dbdma_channel(dbdma_channel::BMAC_RX);
                            }
                        }
                        dbdma_channel::AUDIO_OUT => {
                            let reg_off = (offset - offset::DBDMA_START) & 0xFF;
                            if self
                                .trace
                                .is_enabled(TraceSubsystem::AUDIO, TraceLevel::Debug)
                                && (reg_off == 0 || reg_off == 0x0C)
                            {
                                let st = self.dbdma.channel(ch_idx).map_or(0, |ch| ch.status());
                                self.trace.record(
                                    self.now,
                                    None,
                                    TraceSubsystem::AUDIO,
                                    TraceLevel::Debug,
                                    TraceKind::Text(format!(
                                        "AUDIO_OUT ch8 reg+{reg_off:#04X} <- {value:#010X} (st={st:#06X})"
                                    )),
                                );
                            }
                            self.sync_audio_dma_schedule(0, dbdma_channel::AUDIO_OUT);
                        }
                        dbdma_channel::AUDIO_IN => {
                            let reg_off = (offset - offset::DBDMA_START) & 0xFF;
                            if self
                                .trace
                                .is_enabled(TraceSubsystem::AUDIO, TraceLevel::Debug)
                                && (reg_off == 0 || reg_off == 0x0C)
                            {
                                let st = self.dbdma.channel(ch_idx).map_or(0, |ch| ch.status());
                                self.trace.record(
                                    self.now,
                                    None,
                                    TraceSubsystem::AUDIO,
                                    TraceLevel::Debug,
                                    TraceKind::Text(format!(
                                        "AUDIO_IN ch9 reg+{reg_off:#04X} <- {value:#010X} (st={st:#06X})"
                                    )),
                                );
                            }
                            self.sync_audio_dma_schedule(1, dbdma_channel::AUDIO_IN);
                        }
                        dbdma_channel::MESH_SCSI => {
                            self.mesh_dma_deadline =
                                Some(self.now.saturating_add(MESH_DMA_LATENCY_NS));
                        }
                        dbdma_channel::SWIM3 => {
                            self.swim3_dma_deadline =
                                Some(self.now.saturating_add(SWIM3_DMA_LATENCY_NS));
                        }
                        dbdma_channel::IDE0 => {
                            self.ide_dma_deadline[0] =
                                Some(self.now.saturating_add(IDE_CMD_LATENCY_NS));
                        }
                        dbdma_channel::IDE1 => {
                            self.ide_dma_deadline[1] =
                                Some(self.now.saturating_add(IDE_CMD_LATENCY_NS));
                        }
                        _ => self.step_dbdma_channel(ch_idx),
                    }
                }
                Ok(())
            }
            offset::MESH_START..=offset::MESH_END => {
                let dma_ready = {
                    let mut mesh = self.mesh.lock().unwrap();
                    mesh.write(offset - offset::MESH_START, value, self.now);
                    mesh.is_dma_ready()
                };
                if dma_ready {
                    self.mesh_dma_deadline = Some(self.now.saturating_add(MESH_DMA_LATENCY_NS));
                }
                Ok(())
            }
            offset::BMAC_START..=offset::BMAC_END => {
                self.bmac.lock().unwrap().write_reg(
                    offset - offset::BMAC_START,
                    size,
                    value,
                    self.now,
                )?;
                if self.bmac.lock().unwrap().poll_backend(self.now) {
                    self.step_dbdma_channel(dbdma_channel::BMAC_RX);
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
            offset::AUDIO_START..=offset::AUDIO_END => {
                self.audio.set_now(self.now);
                self.audio.write(offset - offset::AUDIO_START, size, value)
            }
            offset::SWIM3_START..=offset::SWIM3_END => {
                let dma_ready = {
                    let mut swim3 = self.swim3.lock().unwrap();
                    swim3.write(offset - offset::SWIM3_START, value as u8, self.now);
                    swim3.is_dma_ready()
                };
                if dma_ready {
                    self.swim3_dma_deadline = Some(self.now.saturating_add(SWIM3_DMA_LATENCY_NS));
                }
                Ok(())
            }
            offset::VIA1_START..=offset::VIA1_END => {
                self.via_cuda.tick(self.now);
                let reg_idx = (((offset - offset::VIA1_START) >> 9) & 0x0F) as u8;
                self.via_cuda.write_reg(reg_idx, value as u8, self.now);
                Ok(())
            }
            offset::IDE0_START..=offset::IDE0_END => {
                let dma_ready = self.ide0.lock().unwrap().write(
                    offset - offset::IDE0_START,
                    size,
                    value,
                    self.now,
                )?;
                if dma_ready {
                    self.ide_dma_deadline[0] = Some(self.now.saturating_add(IDE_CMD_LATENCY_NS));
                }
                Ok(())
            }
            offset::IDE1_START..=offset::IDE1_END => {
                let dma_ready = self.ide1.lock().unwrap().write(
                    offset - offset::IDE1_START,
                    size,
                    value,
                    self.now,
                )?;
                if dma_ready {
                    self.ide_dma_deadline[1] = Some(self.now.saturating_add(IDE_CMD_LATENCY_NS));
                }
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
        self.mbcr = DEFAULT_MBCR_LE;
        self.fcr = 0;
        self.aux_fcr = 0;
        self.irq.reset_shared();
        self.dbdma.reset();
        self.mesh.lock().unwrap().reset();
        self.mesh_dma_deadline = None;
        self.bmac.lock().unwrap().reset();
        self.bmac_tx_dma_deadline = None;
        self.scc.reset();
        self.audio.reset(hard);
        self.audio_dma_deadline = [None, None];
        self.swim3.lock().unwrap().reset();
        self.swim3_dma_deadline = None;
        self.via_cuda.reset(self.now);
        self.ide0.lock().unwrap().reset();
        self.ide1.lock().unwrap().reset();
        self.ide_dma_deadline = [None, None];
    }

    fn set_now(&mut self, now: VirtTime) {
        self.now = now;
        self.scc.set_now(now);
        self.audio.set_now(now);
    }

    fn take_deadline_dirty(&mut self) -> bool {
        core::mem::take(&mut self.deadline_dirty)
    }

    fn tick(&mut self, now: VirtTime) {
        self.now = now;
        self.scc.set_now(now);
        self.audio.set_now(now);
        self.via_cuda.tick(now);
        self.scc.poll_rx();
        if self.bmac.lock().unwrap().poll_backend(now) {
            self.step_dbdma_channel(dbdma_channel::BMAC_RX);
        }
        if self
            .bmac_tx_dma_deadline
            .is_some_and(|deadline| now >= deadline)
        {
            self.bmac_tx_dma_deadline = None;
            self.step_dbdma_channel(dbdma_channel::BMAC_TX);
            if self.bmac.lock().unwrap().has_rx_frame() {
                self.step_dbdma_channel(dbdma_channel::BMAC_RX);
            }
        }
        self.ide0.lock().unwrap().tick(now);
        self.ide1.lock().unwrap().tick(now);
        self.swim3.lock().unwrap().tick(now);
        if self
            .mesh_dma_deadline
            .is_some_and(|deadline| now >= deadline)
        {
            self.mesh_dma_deadline = None;
            self.step_dbdma_channel(dbdma_channel::MESH_SCSI);
        }
        if self
            .swim3_dma_deadline
            .is_some_and(|deadline| now >= deadline)
        {
            self.swim3_dma_deadline = None;
            self.step_dbdma_channel(dbdma_channel::SWIM3);
        }
        if self.ide_dma_deadline[0].is_some_and(|deadline| now >= deadline) {
            self.ide_dma_deadline[0] = None;
            self.step_dbdma_channel(dbdma_channel::IDE0);
        }
        if self.ide_dma_deadline[1].is_some_and(|deadline| now >= deadline) {
            self.ide_dma_deadline[1] = None;
            self.step_dbdma_channel(dbdma_channel::IDE1);
        }
        if self.audio_dma_deadline[0].is_some_and(|deadline| now >= deadline) {
            self.audio_dma_deadline[0] = None;
            self.step_dbdma_channel(dbdma_channel::AUDIO_OUT);
            self.sync_audio_dma_schedule(0, dbdma_channel::AUDIO_OUT);
        }
        if self.audio_dma_deadline[1].is_some_and(|deadline| now >= deadline) {
            self.audio_dma_deadline[1] = None;
            self.step_dbdma_channel(dbdma_channel::AUDIO_IN);
            self.sync_audio_dma_schedule(1, dbdma_channel::AUDIO_IN);
        }
    }

    fn next_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        let candidates = [
            self.via_cuda.next_deadline(now),
            self.scc.next_rx_deadline(now),
            self.mesh_dma_deadline,
            self.swim3.lock().unwrap().next_deadline(now),
            self.swim3_dma_deadline,
            self.bmac_tx_dma_deadline,
            self.bmac.lock().unwrap().next_rx_deadline(now),
            self.ide0.lock().unwrap().next_deadline(now),
            self.ide1.lock().unwrap().next_deadline(now),
            self.ide_dma_deadline[0],
            self.ide_dma_deadline[1],
            self.audio_dma_deadline[0],
            self.audio_dma_deadline[1],
        ];
        candidates.into_iter().flatten().min()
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
        writer.write_u32(self.dbdma.snapshot_version())?;
        self.dbdma.save_state(writer)?;
        let mesh = self.mesh.lock().unwrap();
        writer.write_u32(mesh.snapshot_version())?;
        mesh.save_state(writer)?;
        drop(mesh);
        writer.write_u64(self.mesh_dma_deadline.map_or(u64::MAX, VirtTime::as_nanos))?;
        let bmac = self.bmac.lock().unwrap();
        writer.write_u32(bmac.snapshot_version())?;
        bmac.save_state(writer)?;
        drop(bmac);
        writer.write_u64(
            self.bmac_tx_dma_deadline
                .map_or(u64::MAX, VirtTime::as_nanos),
        )?;
        writer.write_u32(self.scc.snapshot_version())?;
        self.scc.save_state(writer)?;
        writer.write_u32(self.audio.snapshot_version())?;
        self.audio.save_state(writer)?;
        for deadline in self.audio_dma_deadline {
            writer.write_u64(deadline.map_or(u64::MAX, VirtTime::as_nanos))?;
        }
        let swim3 = self.swim3.lock().unwrap();
        writer.write_u32(swim3.snapshot_version())?;
        swim3.save_state(writer)?;
        drop(swim3);
        writer.write_u64(self.swim3_dma_deadline.map_or(u64::MAX, VirtTime::as_nanos))?;
        writer.write_u32(self.via_cuda.snapshot_version())?;
        self.via_cuda.save_state(writer)?;
        let ide0 = self.ide0.lock().unwrap();
        writer.write_u32(ide0.snapshot_version())?;
        ide0.save_state(writer)?;
        drop(ide0);
        let ide1 = self.ide1.lock().unwrap();
        writer.write_u32(ide1.snapshot_version())?;
        ide1.save_state(writer)?;
        drop(ide1);
        for deadline in self.ide_dma_deadline {
            writer.write_u64(deadline.map_or(u64::MAX, VirtTime::as_nanos))?;
        }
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
        let dbdma_ver = reader.read_u32()?;
        self.dbdma.load_state(dbdma_ver, reader)?;
        let mesh_ver = reader.read_u32()?;
        self.mesh.lock().unwrap().load_state(mesh_ver, reader)?;
        let mesh_dma_ns = reader.read_u64()?;
        self.mesh_dma_deadline =
            (mesh_dma_ns != u64::MAX).then(|| VirtTime::from_nanos(mesh_dma_ns));
        let bmac_ver = reader.read_u32()?;
        self.bmac.lock().unwrap().load_state(bmac_ver, reader)?;
        let bmac_tx_ns = reader.read_u64()?;
        self.bmac_tx_dma_deadline =
            (bmac_tx_ns != u64::MAX).then(|| VirtTime::from_nanos(bmac_tx_ns));
        let scc_ver = reader.read_u32()?;
        self.scc.load_state(scc_ver, reader)?;
        let audio_ver = reader.read_u32()?;
        self.audio.load_state(audio_ver, reader)?;
        for slot in &mut self.audio_dma_deadline {
            let ns = reader.read_u64()?;
            *slot = (ns != u64::MAX).then(|| VirtTime::from_nanos(ns));
        }
        let swim3_ver = reader.read_u32()?;
        self.swim3.lock().unwrap().load_state(swim3_ver, reader)?;
        let swim3_dma_ns = reader.read_u64()?;
        self.swim3_dma_deadline =
            (swim3_dma_ns != u64::MAX).then(|| VirtTime::from_nanos(swim3_dma_ns));
        let via_ver = reader.read_u32()?;
        self.via_cuda.load_state(via_ver, reader)?;
        let ide0_ver = reader.read_u32()?;
        self.ide0.lock().unwrap().load_state(ide0_ver, reader)?;
        let ide1_ver = reader.read_u32()?;
        self.ide1.lock().unwrap().load_state(ide1_ver, reader)?;
        for slot in &mut self.ide_dma_deadline {
            let ns = reader.read_u64()?;
            *slot = (ns != u64::MAX).then(|| VirtTime::from_nanos(ns));
        }
        let nvram_ver = reader.read_u32()?;
        self.nvram.lock().unwrap().load_state(nvram_ver, reader)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use super::*;
    use crate::dma::dbdma::{cmd, cond, key, reg as dma_reg, status as dma_status};
    use rustyppc_core::addr::PhysAddr;
    use rustyppc_core::bus::DmaBus;

    struct TestRam(Mutex<Vec<u8>>);

    impl TestRam {
        fn new(len: usize, fill: u8) -> Self {
            Self(Mutex::new(vec![fill; len]))
        }
    }

    impl DmaBus for TestRam {
        fn read_bytes(&self, addr: PhysAddr, dst: &mut [u8]) -> BusResult<()> {
            let guard = self.0.lock().unwrap();
            let start = addr.raw() as usize;
            let end = start.checked_add(dst.len()).ok_or(BusFault::Unmapped)?;
            if end > guard.len() {
                return Err(BusFault::Unmapped);
            }
            dst.copy_from_slice(&guard[start..end]);
            Ok(())
        }

        fn write_bytes(&self, addr: PhysAddr, src: &[u8]) -> BusResult<()> {
            let mut guard = self.0.lock().unwrap();
            let start = addr.raw() as usize;
            let end = start.checked_add(src.len()).ok_or(BusFault::Unmapped)?;
            if end > guard.len() {
                return Err(BusFault::Unmapped);
            }
            guard[start..end].copy_from_slice(src);
            Ok(())
        }
    }

    #[test]
    fn audio_in_dbdma_supplies_pcm_silence_and_retires_to_stop() {
        let ram = Arc::new(TestRam::new(0x4000, 0xAA));
        let irq = Arc::new(HeathrowIrq::new());
        let mut cfg = HeathrowConfig::minimal(irq);
        cfg.dma = Some(ram.clone());
        let mut heathrow = Heathrow::new(cfg);

        // Build a 2-descriptor AUDIO_IN (Ch 9) ring at 0x0100: INPUT_LAST 64B -> 0x1000, then STOP.
        let in_cmd = (u16::from(cmd::INPUT_LAST) << 12)
            | (u16::from(key::STREAM0) << 8)
            | (u16::from(cond::NEVER) << 4);
        let mut desc0 = [0u8; 16];
        desc0[0..2].copy_from_slice(&64u16.to_le_bytes());
        desc0[2..4].copy_from_slice(&in_cmd.to_le_bytes());
        desc0[4..8].copy_from_slice(&0x1000u32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0100), &desc0).unwrap();

        let stop_cmd = u16::from(cmd::STOP) << 12;
        let mut desc1 = [0u8; 16];
        desc1[2..4].copy_from_slice(&stop_cmd.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0110), &desc1).unwrap();

        let ch9_base = offset::DBDMA_START + (dbdma_channel::AUDIO_IN as u64) * 0x100;
        heathrow
            .write_bar(
                0,
                ch9_base + dma_reg::COMMAND_PTR_LO,
                AccessSize::U32,
                0x0100,
            )
            .unwrap();
        let run_val = ((u32::from(dma_status::RUN) | u32::from(dma_status::WAKE)) << 16)
            | u32::from(dma_status::RUN);
        heathrow
            .write_bar(
                0,
                ch9_base + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                u64::from(run_val),
            )
            .unwrap();

        // Paced AUDIO_IN arms a virtual-time deadline and retires to STOP when ticked.
        let deadline = heathrow
            .next_deadline(VirtTime::ZERO)
            .expect("audio_in deadline armed");
        heathrow.tick(deadline);
        assert_eq!(heathrow.next_deadline(deadline), None);

        // Channel retires cleanly to ACTIVE=0, DEAD=0, and destination buffer is zero-filled.
        let status = heathrow
            .read_bar(0, ch9_base + dma_reg::CHANNEL_STATUS, AccessSize::U32)
            .unwrap() as u16;
        assert_eq!(status & (dma_status::ACTIVE | dma_status::DEAD), 0);

        let mut pcm = [0xFFu8; 64];
        ram.read_bytes(PhysAddr::from_u32(0x1000), &mut pcm)
            .unwrap();
        assert!(pcm.iter().all(|&b| b == 0));
    }

    #[test]
    fn screamer_audio_out_dbdma_paces_and_streams_pcm_over_virtual_time() {
        use crate::audio::AudioSink;
        use crate::audio::screamer::ScreamerCodec;

        #[derive(Default)]
        struct CaptureAudio(Mutex<Vec<(u32, Vec<i16>)>>);
        impl AudioSink for CaptureAudio {
            fn push_samples(&self, sample_rate_hz: u32, interleaved_stereo: &[i16]) {
                self.0
                    .lock()
                    .unwrap()
                    .push((sample_rate_hz, interleaved_stereo.to_vec()));
            }
        }

        let ram = Arc::new(TestRam::new(0x4000, 0x00));
        let irq = Arc::new(HeathrowIrq::new());
        let sink = Arc::new(CaptureAudio::default());
        let mut cfg = HeathrowConfig::minimal(irq.clone());
        cfg.dma = Some(ram.clone());
        cfg.davbus_codec = Some(Box::new(ScreamerCodec::new(Some(sink.clone()))));
        let mut heathrow = Heathrow::new(cfg);

        // Write 512 stereo big-endian frames (2048 bytes = 2 paced chunks) at PA 0x1000.
        let mut raw_pcm = Vec::with_capacity(2048);
        for i in 0..512i16 {
            raw_pcm.extend_from_slice(&(i * 10).to_be_bytes());
            raw_pcm.extend_from_slice(&(-i * 10).to_be_bytes());
        }
        ram.write_bytes(PhysAddr::from_u32(0x1000), &raw_pcm)
            .unwrap();

        // Build AUDIO_OUT (Ch 8) ring at 0x0100: OUTPUT_LAST 2048B with INTR=ALWAYS, then STOP.
        let out_cmd = (u16::from(cmd::OUTPUT_LAST) << 12)
            | (u16::from(key::STREAM0) << 8)
            | (u16::from(cond::ALWAYS) << 4);
        let mut desc0 = [0u8; 16];
        desc0[0..2].copy_from_slice(&2048u16.to_le_bytes());
        desc0[2..4].copy_from_slice(&out_cmd.to_le_bytes());
        desc0[4..8].copy_from_slice(&0x1000u32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0100), &desc0).unwrap();

        let stop_cmd = u16::from(cmd::STOP) << 12;
        let mut desc1 = [0u8; 16];
        desc1[2..4].copy_from_slice(&stop_cmd.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0110), &desc1).unwrap();

        // Program 44.1 kHz and start Ch 8.
        heathrow
            .write_bar(0, offset::AUDIO_START, AccessSize::U32, 0)
            .unwrap();
        let ch8_base = offset::DBDMA_START + (dbdma_channel::AUDIO_OUT as u64) * 0x100;
        heathrow
            .write_bar(
                0,
                ch8_base + dma_reg::COMMAND_PTR_LO,
                AccessSize::U32,
                0x0100,
            )
            .unwrap();
        let run_val = ((u32::from(dma_status::RUN) | u32::from(dma_status::WAKE)) << 16)
            | u32::from(dma_status::RUN);
        heathrow
            .write_bar(
                0,
                ch8_base + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                u64::from(run_val),
            )
            .unwrap();

        // No synchronous drain on write_bar; two virtual-time ticks consume 256 + 256 frames.
        assert!(sink.0.lock().unwrap().is_empty());
        let d1 = heathrow
            .next_deadline(VirtTime::ZERO)
            .expect("first audio chunk deadline");
        heathrow.tick(d1);
        assert_eq!(sink.0.lock().unwrap().len(), 1);
        assert_eq!(sink.0.lock().unwrap()[0].1.len(), 512);
        // First chunk only finished half of the 2048-byte descriptor -> IRQ 8 not raised yet.
        assert_eq!(irq.read_reg(0x20, AccessSize::U32).unwrap() & (1 << 8), 0);

        let d2 = heathrow
            .next_deadline(d1)
            .expect("second audio chunk deadline");
        heathrow.tick(d2);
        assert_eq!(sink.0.lock().unwrap().len(), 2);
        assert_eq!(sink.0.lock().unwrap()[1].1[0], 2560);
        assert_eq!(sink.0.lock().unwrap()[1].1[1], -2560);
        // Descriptor completed -> IRQ 8 fired and STOP cleared the audio deadline.
        irq.write_reg(0x24, AccessSize::U32, 1 << 8).unwrap();
        assert_ne!(irq.read_reg(0x20, AccessSize::U32).unwrap() & (1 << 8), 0);
        assert_eq!(heathrow.next_deadline(d2), None);
    }

    #[test]
    fn audio_out_dbdma_executes_load_quad_frame_count_and_store_quad() {
        #[derive(Default)]
        struct CaptureFrames(Mutex<Vec<i16>>);

        impl crate::audio::AudioSink for CaptureFrames {
            fn push_samples(&self, _sample_rate_hz: u32, interleaved_stereo: &[i16]) {
                self.0.lock().unwrap().extend_from_slice(interleaved_stereo);
            }
        }

        let ram = Arc::new(TestRam::new(0x4000, 0x00));
        let irq = Arc::new(HeathrowIrq::new());
        let sink = Arc::new(CaptureFrames::default());
        let mut cfg = HeathrowConfig::minimal(irq.clone());
        cfg.dma = Some(ram.clone());
        cfg.davbus_codec = Some(Box::new(crate::audio::screamer::ScreamerCodec::new(Some(
            sink.clone(),
        ))));
        let mut heathrow = Heathrow::new(cfg);

        // Program Heathrow BAR0 at 0xF300_0000 and seed Screamer FRAME_COUNT (+0x50).
        heathrow
            .config_mut()
            .write(0x10, AccessSize::U32, 0xF300_0000);
        heathrow
            .write_bar(0, offset::AUDIO_START + 0x50, AccessSize::U32, 0x1234_5678)
            .unwrap();

        // Write 512 stereo frames (2048 B = 2 paced chunks) at PA 0x1000.
        let mut raw_pcm = Vec::with_capacity(2048);
        for i in 0..512i16 {
            raw_pcm.extend_from_slice(&(i + 1).to_be_bytes());
            raw_pcm.extend_from_slice(&(-(i + 1)).to_be_bytes());
        }
        ram.write_bytes(PhysAddr::from_u32(0x1000), &raw_pcm)
            .unwrap();

        // Classic Sound Manager sequence:
        // [0] LOAD_QUAD key=SYSTEM req=4 addr=0xF3014050 (Screamer FRAME_COUNT)
        // [1] OUTPUT_LAST 2048 B from 0x1000
        // [2] STORE_QUAD key=SYSTEM INTR=ALWAYS addr=0x0800 data=0xCAFE_BABE
        // [3] STOP
        let load_cmd = (u16::from(cmd::LOAD_QUAD) << 12) | (u16::from(key::SYSTEM) << 8);
        let mut d0 = [0u8; 16];
        d0[0..2].copy_from_slice(&4u16.to_le_bytes());
        d0[2..4].copy_from_slice(&load_cmd.to_le_bytes());
        d0[4..8].copy_from_slice(&0xF301_4050u32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0100), &d0).unwrap();

        let out_cmd = (u16::from(cmd::OUTPUT_LAST) << 12) | (u16::from(key::STREAM0) << 8);
        let mut d1 = [0u8; 16];
        d1[0..2].copy_from_slice(&2048u16.to_le_bytes());
        d1[2..4].copy_from_slice(&out_cmd.to_le_bytes());
        d1[4..8].copy_from_slice(&0x1000u32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0110), &d1).unwrap();

        let store_cmd = (u16::from(cmd::STORE_QUAD) << 12)
            | (u16::from(key::SYSTEM) << 8)
            | (u16::from(cond::ALWAYS) << 4);
        let mut d2 = [0u8; 16];
        d2[0..2].copy_from_slice(&4u16.to_le_bytes());
        d2[2..4].copy_from_slice(&store_cmd.to_le_bytes());
        d2[4..8].copy_from_slice(&0x0800u32.to_le_bytes());
        d2[8..12].copy_from_slice(&0xCAFE_BABEu32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0120), &d2).unwrap();

        let stop_cmd = u16::from(cmd::STOP) << 12;
        let mut d3 = [0u8; 16];
        d3[2..4].copy_from_slice(&stop_cmd.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0130), &d3).unwrap();

        let ch8_base = offset::DBDMA_START + (dbdma_channel::AUDIO_OUT as u64) * 0x100;
        heathrow
            .write_bar(
                0,
                ch8_base + dma_reg::COMMAND_PTR_LO,
                AccessSize::U32,
                0x0100,
            )
            .unwrap();
        let run_val = ((u32::from(dma_status::RUN) | u32::from(dma_status::WAKE)) << 16)
            | u32::from(dma_status::RUN);
        heathrow
            .write_bar(
                0,
                ch8_base + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                u64::from(run_val),
            )
            .unwrap();

        // Advance strictly on the two virtual-time audio chunk deadlines.
        let t1 = heathrow
            .next_deadline(VirtTime::ZERO)
            .expect("first audio deadline");
        heathrow.tick(t1);
        let t2 = heathrow.next_deadline(t1).expect("second audio deadline");
        heathrow.tick(t2);
        assert_eq!(heathrow.next_deadline(t2), None);

        // LOAD_QUAD wrote Screamer FRAME_COUNT back into descriptor 0's cmdDep slot (+0x08).
        let mut loaded = [0u8; 4];
        ram.read_bytes(PhysAddr::from_u32(0x0108), &mut loaded)
            .unwrap();
        assert_eq!(u32::from_le_bytes(loaded), 0x1234_5678);

        // Both 256-frame chunks streamed cleanly and retired to STOP without DEAD.
        assert_eq!(sink.0.lock().unwrap().len(), 1024);
        let st = heathrow
            .read_bar(0, ch8_base + dma_reg::CHANNEL_STATUS, AccessSize::U32)
            .unwrap() as u16;
        assert_eq!(st & (dma_status::ACTIVE | dma_status::DEAD), 0);

        // STORE_QUAD wrote its completion tag to RAM and raised Heathrow IRQ 8.
        let mut tag = [0u8; 4];
        ram.read_bytes(PhysAddr::from_u32(0x0800), &mut tag)
            .unwrap();
        assert_eq!(u32::from_le_bytes(tag), 0xCAFE_BABE);
        irq.write_reg(0x24, AccessSize::U32, 1 << 8).unwrap();
        assert_ne!(irq.read_reg(0x20, AccessSize::U32).unwrap() & (1 << 8), 0);

        // FRAME_COUNT incremented by all 512 stereo frames.
        assert_eq!(
            heathrow
                .read_bar(0, offset::AUDIO_START + 0x50, AccessSize::U32)
                .unwrap(),
            0x1234_5678 + 512
        );
    }

    #[test]
    fn audio_in_store_quad_starts_audio_out_channel_and_streams_pcm() {
        #[derive(Default)]
        struct CaptureFrames(Mutex<Vec<i16>>);

        impl crate::audio::AudioSink for CaptureFrames {
            fn push_samples(&self, _sample_rate_hz: u32, interleaved_stereo: &[i16]) {
                self.0.lock().unwrap().extend_from_slice(interleaved_stereo);
            }
        }

        let ram = Arc::new(TestRam::new(0x4000, 0x00));
        let irq = Arc::new(HeathrowIrq::new());
        let sink = Arc::new(CaptureFrames::default());
        let mut cfg = HeathrowConfig::minimal(irq.clone());
        cfg.dma = Some(ram.clone());
        cfg.davbus_codec = Some(Box::new(crate::audio::screamer::ScreamerCodec::new(Some(
            sink.clone(),
        ))));
        let mut heathrow = Heathrow::new(cfg);

        heathrow
            .config_mut()
            .write(0x10, AccessSize::U32, 0xF300_0000);

        // Ch 8 PCM buffer: 256 stereo frames (1024 B) at PA 0x2000.
        let mut pcm = Vec::with_capacity(1024);
        for i in 0..256i16 {
            pcm.extend_from_slice(&(i * 32).to_be_bytes());
            pcm.extend_from_slice(&(-i * 32).to_be_bytes());
        }
        ram.write_bytes(PhysAddr::from_u32(0x2000), &pcm).unwrap();

        // Ch 8 ring at PA 0x0200: OUTPUT_LAST 1024 B -> STOP.
        let out_cmd = (u16::from(cmd::OUTPUT_LAST) << 12) | (u16::from(key::STREAM0) << 8);
        let mut c8_d0 = [0u8; 16];
        c8_d0[0..2].copy_from_slice(&1024u16.to_le_bytes());
        c8_d0[2..4].copy_from_slice(&out_cmd.to_le_bytes());
        c8_d0[4..8].copy_from_slice(&0x2000u32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0200), &c8_d0).unwrap();

        let stop_cmd = u16::from(cmd::STOP) << 12;
        let mut stop_desc = [0u8; 16];
        stop_desc[2..4].copy_from_slice(&stop_cmd.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0210), &stop_desc)
            .unwrap();

        // Program Ch 8 CommandPtrLo WITHOUT starting Ch 8 directly (matches Sound Manager).
        let ch8_base = offset::DBDMA_START + (dbdma_channel::AUDIO_OUT as u64) * 0x100;
        heathrow
            .write_bar(
                0,
                ch8_base + dma_reg::COMMAND_PTR_LO,
                AccessSize::U32,
                0x0200,
            )
            .unwrap();

        // Ch 9 ring at PA 0x0100: STORE_QUAD(key=SYSTEM, 0xF3008800, 0xC8008000) -> STOP.
        let store_cmd = (u16::from(cmd::STORE_QUAD) << 12) | (u16::from(key::SYSTEM) << 8);
        let mut c9_d0 = [0u8; 16];
        c9_d0[0..2].copy_from_slice(&4u16.to_le_bytes());
        c9_d0[2..4].copy_from_slice(&store_cmd.to_le_bytes());
        c9_d0[4..8].copy_from_slice(&0xF300_8800u32.to_le_bytes());
        c9_d0[8..12].copy_from_slice(&0xC800_8000u32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0100), &c9_d0).unwrap();
        ram.write_bytes(PhysAddr::from_u32(0x0110), &stop_desc)
            .unwrap();

        // Start only Ch 9 (AUDIO_IN).
        let ch9_base = offset::DBDMA_START + (dbdma_channel::AUDIO_IN as u64) * 0x100;
        heathrow
            .write_bar(
                0,
                ch9_base + dma_reg::COMMAND_PTR_LO,
                AccessSize::U32,
                0x0100,
            )
            .unwrap();
        let run_val = ((u32::from(dma_status::RUN) | u32::from(dma_status::WAKE)) << 16)
            | u32::from(dma_status::RUN);
        heathrow
            .write_bar(
                0,
                ch9_base + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                u64::from(run_val),
            )
            .unwrap();

        // First virtual-time tick executes Ch 9's STORE_QUAD, which starts Ch 8 and arms Ch 8's deadline.
        let t1 = heathrow
            .next_deadline(VirtTime::ZERO)
            .expect("Ch 9 deadline");
        heathrow.tick(t1);
        let ch8_st = heathrow
            .read_bar(0, ch8_base + dma_reg::CHANNEL_STATUS, AccessSize::U32)
            .unwrap() as u16;
        assert_ne!(ch8_st & dma_status::RUN, 0);
        assert_ne!(ch8_st & dma_status::ACTIVE, 0);

        // Second virtual-time tick executes Ch 8 and streams all 256 stereo frames.
        let t2 = heathrow.next_deadline(t1).expect("Ch 8 deadline");
        heathrow.tick(t2);
        assert_eq!(sink.0.lock().unwrap().len(), 512);
        assert_eq!(sink.0.lock().unwrap()[2], 32);
        assert_eq!(sink.0.lock().unwrap()[3], -32);
        assert_eq!(heathrow.next_deadline(t2), None);
    }

    #[test]
    fn empty_mesh_scsi_completes_reset_select_timeout_and_irq() {
        let irq = Arc::new(HeathrowIrq::new());
        let mut heathrow = Heathrow::new(HeathrowConfig::minimal(irq.clone()));

        let mesh_r = |h: &mut Heathrow, reg_off: u64| -> u8 {
            h.read_bar(0, offset::MESH_START + reg_off, AccessSize::U8)
                .unwrap() as u8
        };
        let mesh_w = |h: &mut Heathrow, reg_off: u64, val: u8| {
            h.write_bar(
                0,
                offset::MESH_START + reg_off,
                AccessSize::U8,
                u64::from(val),
            )
            .unwrap();
        };

        // MESH_ID (0xE0) reports Heathrow's 0xE2 cell identifier.
        assert_eq!(mesh_r(&mut heathrow, 0xE0), 0xE2);

        // Enable all 3 MESH interrupt classes (CMDDONE | EXCEPTION | ERROR) via INTR_MASK (0x90).
        mesh_w(&mut heathrow, 0x90, 0x07);

        // RESETMESH (0x0E) sets CMDDONE in INTERRUPT (0xA0) and masks interrupts per CHRPIO Table 290.
        mesh_w(&mut heathrow, 0x30, 0x0E);
        assert_eq!(mesh_r(&mut heathrow, 0xA0), 0x01);
        assert_eq!(mesh_r(&mut heathrow, 0x90), 0x00);
        // Re-enable all 3 MESH interrupt classes (CMDDONE | EXCEPTION | ERROR) via INTR_MASK (0x90).
        mesh_w(&mut heathrow, 0x90, 0x07);
        assert_ne!(
            irq.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << line::MESH_SCSI.0),
            0
        );
        mesh_w(&mut heathrow, 0xA0, 0x07);
        assert_eq!(
            irq.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << line::MESH_SCSI.0),
            0
        );

        // ARBITRATE (0x01) wins the empty bus (BSY=1 in BUS_STATUS1 0x50, CMDDONE=1).
        mesh_w(&mut heathrow, 0x30, 0x01);
        assert_eq!(mesh_r(&mut heathrow, 0x50), 0x40);
        assert_eq!(mesh_r(&mut heathrow, 0xA0), 0x01);
        mesh_w(&mut heathrow, 0xA0, 0x01);

        // SELECT (0x02) to DEST_ID (0xC0) times out cleanly with EXC_SELTO (0x70) and CMDDONE|EXCEPTION.
        mesh_w(&mut heathrow, 0xC0, 3);
        mesh_w(&mut heathrow, 0x30, 0x02);
        assert_eq!(mesh_r(&mut heathrow, 0x50), 0x00);
        assert_eq!(mesh_r(&mut heathrow, 0x70), 0x01);
        assert_eq!(mesh_r(&mut heathrow, 0xA0), 0x03);
        assert_ne!(
            irq.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << line::MESH_SCSI.0),
            0
        );

        // Clearing INT_EXCEPTION clears EXCEPTION and deasserts IRQ 12.
        mesh_w(&mut heathrow, 0xA0, 0x03);
        assert_eq!(mesh_r(&mut heathrow, 0x70), 0x00);
        assert_eq!(mesh_r(&mut heathrow, 0xA0), 0x00);
        assert_eq!(
            irq.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << line::MESH_SCSI.0),
            0
        );
    }

    #[test]
    fn mesh_dbdma_ch0_reads_scsi_disk_sector_through_heathrow() {
        use crate::storage::MemoryBlock;
        use crate::storage::mesh::seq;
        use crate::storage::scsi::{ScsiDevice, ScsiDisk};

        let ram = Arc::new(TestRam::new(0x4000, 0x00));
        let irq = Arc::new(HeathrowIrq::new());
        let mut disk_bytes = vec![0u8; 4 * 512];
        disk_bytes[512..516].copy_from_slice(b"ER\x02\x00");
        disk_bytes[516..1024].fill(0x3D);
        let mut cfg = HeathrowConfig::minimal(irq);
        cfg.dma = Some(ram.clone());
        cfg.scsi_targets[0] = Some(ScsiDevice::Disk(ScsiDisk::new(Box::new(
            MemoryBlock::from_bytes(disk_bytes, 512, false),
        ))));
        let mut heathrow = Heathrow::new(cfg);

        let mesh_w = |h: &mut Heathrow, reg_off: u64, val: u8| {
            h.write_bar(
                0,
                offset::MESH_START + reg_off,
                AccessSize::U8,
                u64::from(val),
            )
            .unwrap();
        };
        let mesh_r = |h: &mut Heathrow, reg_off: u64| -> u8 {
            h.read_bar(0, offset::MESH_START + reg_off, AccessSize::U8)
                .unwrap() as u8
        };

        // Select ID 0 and send READ(10) LBA 1 count 1 (512 bytes).
        mesh_w(&mut heathrow, 0xC0, 0);
        mesh_w(&mut heathrow, 0x30, seq::SELECT);
        mesh_w(&mut heathrow, 0xA0, 0x07);
        mesh_w(&mut heathrow, 0x00, 10);
        mesh_w(&mut heathrow, 0x30, seq::COMMAND);
        for &b in &[0x28u8, 0, 0, 0, 0, 1, 0, 0, 1, 0] {
            mesh_w(&mut heathrow, 0x20, b);
        }
        mesh_w(&mut heathrow, 0xA0, 0x07);

        // Program DBDMA Ch 0 (MESH_SCSI) ring at 0x0100: INPUT_LAST 512 B -> 0x1000, then STOP.
        let in_cmd = (u16::from(cmd::INPUT_LAST) << 12)
            | (u16::from(key::STREAM0) << 8)
            | (u16::from(cond::NEVER) << 4);
        let mut desc0 = [0u8; 16];
        desc0[0..2].copy_from_slice(&512u16.to_le_bytes());
        desc0[2..4].copy_from_slice(&in_cmd.to_le_bytes());
        desc0[4..8].copy_from_slice(&0x1000u32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0100), &desc0).unwrap();
        let stop_cmd = u16::from(cmd::STOP) << 12;
        let mut desc1 = [0u8; 16];
        desc1[2..4].copy_from_slice(&stop_cmd.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0110), &desc1).unwrap();

        let ch0_base = offset::DBDMA_START + (dbdma_channel::MESH_SCSI as u64) * 0x100;
        heathrow
            .write_bar(
                0,
                ch0_base + dma_reg::COMMAND_PTR_LO,
                AccessSize::U32,
                0x0100,
            )
            .unwrap();
        let run_val = ((u32::from(dma_status::RUN) | u32::from(dma_status::WAKE)) << 16)
            | u32::from(dma_status::RUN);
        heathrow
            .write_bar(
                0,
                ch0_base + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                u64::from(run_val),
            )
            .unwrap();

        // Issue MESH DATAIN | DMA_MODE for 512 bytes, then advance virtual time to deadline.
        mesh_w(&mut heathrow, 0x00, 0x00);
        mesh_w(&mut heathrow, 0x10, 0x02);
        mesh_w(&mut heathrow, 0x30, seq::DATAIN | seq::DMA_MODE);
        let deadline = heathrow
            .next_deadline(VirtTime::ZERO)
            .expect("mesh dma deadline armed");
        heathrow.tick(deadline);

        assert_eq!(mesh_r(&mut heathrow, 0xA0) & 0x01, 0x01);
        let mut out = [0u8; 512];
        ram.read_bytes(PhysAddr::from_u32(0x1000), &mut out)
            .unwrap();
        assert_eq!(&out[..4], b"ER\x02\x00");
        assert!(out[4..].iter().all(|&b| b == 0x3D));
    }

    #[test]
    fn mesh_dbdma_ch0_executes_non_stream_commands_and_flush_when_mesh_idle() {
        let ram = Arc::new(TestRam::new(0x4000, 0x00));
        ram.write_bytes(PhysAddr::from_u32(0x0200), &0xCAFE_BABEu32.to_le_bytes())
            .unwrap();
        let irq = Arc::new(HeathrowIrq::new());
        let mut cfg = HeathrowConfig::minimal(irq);
        cfg.dma = Some(ram.clone());
        let mut heathrow = Heathrow::new(cfg);

        // Program DBDMA Ch 0 with LOAD_QUAD (KEY_SYSTEM) + STOP while MESH is idle (no DMA_MODE).
        let load_cmd = (u16::from(cmd::LOAD_QUAD) << 12) | (u16::from(key::SYSTEM) << 8);
        let mut desc0 = [0u8; 16];
        desc0[0..2].copy_from_slice(&4u16.to_le_bytes());
        desc0[2..4].copy_from_slice(&load_cmd.to_le_bytes());
        desc0[4..8].copy_from_slice(&0x0200u32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0100), &desc0).unwrap();
        let stop_cmd = u16::from(cmd::STOP) << 12;
        let mut desc1 = [0u8; 16];
        desc1[2..4].copy_from_slice(&stop_cmd.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0110), &desc1).unwrap();

        let ch0_base = offset::DBDMA_START + (dbdma_channel::MESH_SCSI as u64) * 0x100;
        heathrow
            .write_bar(
                0,
                ch0_base + dma_reg::COMMAND_PTR_LO,
                AccessSize::U32,
                0x0100,
            )
            .unwrap();
        let run_val = (u32::from(dma_status::RUN) << 16) | u32::from(dma_status::RUN);
        heathrow
            .write_bar(
                0,
                ch0_base + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                u64::from(run_val),
            )
            .unwrap();

        // Channel must advance even though MESH has no active DMA phase.
        let deadline = heathrow
            .next_deadline(VirtTime::ZERO)
            .expect("mesh dbdma deadline must be armed on channel control write");
        heathrow.tick(deadline);

        let st = heathrow
            .read_bar(0, ch0_base + dma_reg::CHANNEL_STATUS, AccessSize::U32)
            .unwrap() as u16;
        assert_eq!(st & dma_status::ACTIVE, 0);
        assert_eq!(st & dma_status::DEAD, 0);
        let mut loaded = [0u8; 4];
        ram.read_bytes(PhysAddr::from_u32(0x0108), &mut loaded)
            .unwrap();
        assert_eq!(u32::from_le_bytes(loaded), 0xCAFE_BABE);

        // Issuing FLUSH while MESH is idle must also be serviced and cleared.
        let flush_val = (u32::from(dma_status::FLUSH) << 16) | u32::from(dma_status::FLUSH);
        heathrow
            .write_bar(
                0,
                ch0_base + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                u64::from(flush_val),
            )
            .unwrap();
        let flush_deadline = heathrow
            .next_deadline(deadline)
            .expect("mesh dbdma flush deadline armed");
        heathrow.tick(flush_deadline);
        let st_after = heathrow
            .read_bar(0, ch0_base + dma_reg::CHANNEL_STATUS, AccessSize::U32)
            .unwrap() as u16;
        assert_eq!(st_after & dma_status::FLUSH, 0);
    }

    #[test]
    fn bmac_dbdma_tx_loopback_rx_and_enet_rom_work_through_heathrow() {
        use crate::net::bmac::{bits as bmac_bits, reg as bmac_reg};

        let ram = Arc::new(TestRam::new(0x8000, 0x00));
        let irq = Arc::new(HeathrowIrq::new());
        let mut cfg = HeathrowConfig::minimal(Arc::clone(&irq));
        cfg.dma = Some(ram.clone());
        cfg.mac_address = [0x00, 0x05, 0x02, 0x12, 0x34, 0x56];
        let mut heathrow = Heathrow::new(cfg);

        // ENET_ROM at 0x19000 returns bit-reversed MAC bytes at 16-byte stride.
        for (i, &expected) in [0x00u8, 0x05, 0x02, 0x12, 0x34, 0x56].iter().enumerate() {
            let b = heathrow
                .read_bar(
                    0,
                    offset::ENET_ROM_START + (i as u64) * 0x10,
                    AccessSize::U8,
                )
                .unwrap() as u8;
            assert_eq!(b, expected.reverse_bits());
        }

        // Enable BMAC TX/RX in XIF loopback mode with CRC_NO_STRIP.
        let bmac_w = |h: &mut Heathrow, reg: u64, val: u16| {
            h.write_bar(0, offset::BMAC_START + reg, AccessSize::U16, u64::from(val))
                .unwrap();
        };
        bmac_w(
            &mut heathrow,
            bmac_reg::XIFC,
            bmac_bits::XIFC_TX_OUTPUT_ENABLE | bmac_bits::XIFC_XIF_LOOPBACK,
        );
        bmac_w(&mut heathrow, bmac_reg::TXCFG, bmac_bits::TXCFG_MAC_ENABLE);
        bmac_w(
            &mut heathrow,
            bmac_reg::RXCFG,
            bmac_bits::RXCFG_MAC_ENABLE | bmac_bits::RXCFG_CRC_NO_STRIP,
        );

        // Place a 60-byte Ethernet frame at RAM 0x1000.
        let mut tx_frame = vec![0u8; 60];
        tx_frame[0..6].copy_from_slice(&[0x00, 0x05, 0x02, 0x12, 0x34, 0x56]);
        tx_frame[6..12].copy_from_slice(&[0x00, 0x05, 0x02, 0x12, 0x34, 0x56]);
        tx_frame[12..14].copy_from_slice(&[0x08, 0x00]);
        tx_frame[14..18].copy_from_slice(b"PING");
        ram.write_bytes(PhysAddr::from_u32(0x1000), &tx_frame)
            .unwrap();

        // Arm RX DBDMA Ch 3 at 0x0300: INPUT_LAST 1520B -> 0x2000 (INTR_ALWAYS), then STOP.
        let rx_cmd = (u16::from(cmd::INPUT_LAST) << 12) | (u16::from(cond::ALWAYS) << 4);
        let mut rx_d0 = [0u8; 16];
        rx_d0[0..2].copy_from_slice(&1520u16.to_le_bytes());
        rx_d0[2..4].copy_from_slice(&rx_cmd.to_le_bytes());
        rx_d0[4..8].copy_from_slice(&0x2000u32.to_le_bytes());
        let mut stop_desc = [0u8; 16];
        stop_desc[2..4].copy_from_slice(&(u16::from(cmd::STOP) << 12).to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0300), &rx_d0).unwrap();
        ram.write_bytes(PhysAddr::from_u32(0x0310), &stop_desc)
            .unwrap();

        let rx_ch = offset::DBDMA_START + (dbdma_channel::BMAC_RX as u64) * 0x100;
        heathrow
            .write_bar(0, rx_ch + dma_reg::COMMAND_PTR_LO, AccessSize::U32, 0x0300)
            .unwrap();
        let run_wake = u64::from(dma_status::RUN | dma_status::WAKE);
        heathrow
            .write_bar(
                0,
                rx_ch + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                (run_wake << 16) | run_wake,
            )
            .unwrap();

        // Arm TX DBDMA Ch 2 at 0x0200 with Linux-style WAIT_IFCLR on S5 (`wait_sel = 0x0020_0020`).
        let tx_cmd = (u16::from(cmd::OUTPUT_LAST) << 12)
            | (u16::from(cond::ALWAYS) << 4)
            | u16::from(cond::IF_FALSE);
        let mut tx_d0 = [0u8; 16];
        tx_d0[0..2].copy_from_slice(&60u16.to_le_bytes());
        tx_d0[2..4].copy_from_slice(&tx_cmd.to_le_bytes());
        tx_d0[4..8].copy_from_slice(&0x1000u32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0200), &tx_d0).unwrap();
        ram.write_bytes(PhysAddr::from_u32(0x0210), &stop_desc)
            .unwrap();

        let tx_ch = offset::DBDMA_START + (dbdma_channel::BMAC_TX as u64) * 0x100;
        heathrow
            .write_bar(
                0,
                tx_ch + dma_reg::WAIT_SELECT,
                AccessSize::U32,
                0x0020_0020,
            )
            .unwrap();
        heathrow
            .write_bar(0, tx_ch + dma_reg::COMMAND_PTR_LO, AccessSize::U32, 0x0200)
            .unwrap();
        heathrow
            .write_bar(
                0,
                tx_ch + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                (run_wake << 16) | run_wake,
            )
            .unwrap();

        // Advance past TX DMA virtual-time latency; loopback delivers 60B + 4B FCS + 2B status = 66B.
        heathrow.tick(VirtTime::from_nanos(BMAC_TX_LATENCY_NS));

        let mut rx_status_word = [0u8; 4];
        ram.read_bytes(PhysAddr::from_u32(0x030C), &mut rx_status_word)
            .unwrap();
        let rx_res = u16::from_le_bytes([rx_status_word[0], rx_status_word[1]]);
        let rx_xfer = u16::from_le_bytes([rx_status_word[2], rx_status_word[3]]);
        assert_ne!(rx_xfer & dma_status::ACTIVE, 0);
        assert_eq!(1520 - rx_res, 66);

        let mut rx_buf = [0u8; 66];
        ram.read_bytes(PhysAddr::from_u32(0x2000), &mut rx_buf)
            .unwrap();
        assert_eq!(&rx_buf[..60], &tx_frame[..]);
        assert_eq!(u16::from_be_bytes([rx_buf[64], rx_buf[65]]), 64);

        // High-bank DBDMA edge IRQs 32 (TX) and 33 (RX) are both latched in EVENTS & LEVELS.
        irq.write_reg(0x14, AccessSize::U32, (1 << 0) | (1 << 1))
            .unwrap();
        let high_events = irq.read_reg(0x10, AccessSize::U32).unwrap() as u32;
        assert_ne!(high_events & (1 << 0), 0); // IRQ 32 BMAC_TX_DMA
        assert_ne!(high_events & (1 << 1), 0); // IRQ 33 BMAC_RX_DMA
    }

    #[test]
    fn swim3_dbdma_ch1_reads_floppy_sector_into_ram() {
        use crate::storage::MemoryBlock;
        use crate::storage::swim3::{
            FLOPPY_HD_SIZE_BYTES, FLOPPY_SECTOR_SIZE, control as s_ctrl, reg as s_reg,
        };

        let irq = Arc::new(HeathrowIrq::new());
        let ram = Arc::new(TestRam::new(0x4000, 0));
        let mut disk_bytes = vec![0u8; FLOPPY_HD_SIZE_BYTES as usize];
        // Track 0, Head 0, Sector 2 -> LBA 1 -> offset 512.
        disk_bytes[512..520].copy_from_slice(b"FLOPPY01");

        let mut cfg = HeathrowConfig::minimal(Arc::clone(&irq));
        cfg.dma = Some(Arc::clone(&ram) as Arc<dyn DmaBus>);
        cfg.floppy_media = Some(Box::new(MemoryBlock::from_bytes(
            disk_bytes,
            FLOPPY_SECTOR_SIZE as u32,
            false,
        )));
        let mut heathrow = Heathrow::new(cfg);

        // Build DBDMA Ch 1 descriptor ring at 0x0200: INPUT_LAST 512B -> 0x1000 (INTR_ALWAYS), STOP.
        let in_cmd = (u16::from(cmd::INPUT_LAST) << 12) | (u16::from(cond::ALWAYS) << 4);
        let mut d0 = [0u8; 16];
        d0[0..2].copy_from_slice(&512u16.to_le_bytes());
        d0[2..4].copy_from_slice(&in_cmd.to_le_bytes());
        d0[4..8].copy_from_slice(&0x1000u32.to_le_bytes());
        let mut d1 = [0u8; 16];
        d1[2..4].copy_from_slice(&(u16::from(cmd::STOP) << 12).to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0200), &d0).unwrap();
        ram.write_bytes(PhysAddr::from_u32(0x0210), &d1).unwrap();

        let ch1 = offset::DBDMA_START + (dbdma_channel::SWIM3 as u64) * 0x100;
        heathrow
            .write_bar(0, ch1 + dma_reg::COMMAND_PTR_LO, AccessSize::U32, 0x0200)
            .unwrap();
        let run_wake = u64::from(dma_status::RUN | dma_status::WAKE);
        heathrow
            .write_bar(
                0,
                ch1 + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                (run_wake << 16) | run_wake,
            )
            .unwrap();

        // Program SWIM3 to read 1 sector starting at sector 2 on track 0 head 0.
        let sw_w = |h: &mut Heathrow, r: u8, val: u8| {
            h.write_bar(
                0,
                offset::SWIM3_START + (u64::from(r) << 4),
                AccessSize::U8,
                u64::from(val),
            )
            .unwrap();
        };
        sw_w(&mut heathrow, s_reg::CONTROL_BIS, s_ctrl::DRIVE_ENABLE);
        sw_w(&mut heathrow, s_reg::SECTOR, 2);
        sw_w(&mut heathrow, s_reg::NSECT, 1);
        sw_w(&mut heathrow, s_reg::CONTROL_BIS, s_ctrl::DO_ACTION);

        // Advance past SWIM3 DBDMA latency.
        heathrow.tick(VirtTime::from_nanos(SWIM3_DMA_LATENCY_NS));

        let mut dst = [0u8; 8];
        ram.read_bytes(PhysAddr::from_u32(0x1000), &mut dst)
            .unwrap();
        assert_eq!(&dst, b"FLOPPY01");

        // DBDMA Ch 1 IRQ (IRQ 1) latched in low bank EVENTS.
        irq.write_reg(0x24, AccessSize::U32, 1 << 1).unwrap();
        let low_events = irq.read_reg(0x20, AccessSize::U32).unwrap() as u32;
        assert_ne!(low_events & (1 << 1), 0);
        assert_eq!(heathrow.swim3_handle().lock().unwrap().io_ops(), 1);

        // Desktop Gossamer MBCR defaults to MB_ID = 0x7 (no media bay) and keeps ID pins read-only.
        let mbcr = heathrow.read_bar(0, offset::MBCR, AccessSize::U32).unwrap() as u32;
        assert_eq!((mbcr >> 12) & 0x0F, 0x7);
        heathrow
            .write_bar(0, offset::MBCR, AccessSize::U32, 0x0000_0009)
            .unwrap();
        let mbcr_after = heathrow.read_bar(0, offset::MBCR, AccessSize::U32).unwrap() as u32;
        assert_eq!(mbcr_after, 0x0000_7009);
    }

    #[test]
    fn bmac_tx_dbdma_ch2_handles_load_quad_on_bmac_mmio_without_dead() {
        use crate::net::bmac::{bits as bmac_bits, reg as bmac_reg};

        let irq = Arc::new(HeathrowIrq::new());
        let ram = Arc::new(TestRam::new(0x4000, 0));
        let mut cfg = HeathrowConfig::minimal(Arc::clone(&irq));
        cfg.dma = Some(Arc::clone(&ram) as Arc<dyn DmaBus>);
        let mut heathrow = Heathrow::new(cfg);

        // Assign Heathrow BAR0 to 0xF300_0000 so BMAC STATUS sits at 0xF301_1200.
        heathrow
            .config_mut()
            .write(0x10, AccessSize::U32, 0xF300_0000);

        // Enable BMAC TX + internal loopback + TX/RX MAC so OUTPUT_LAST finishes cleanly.
        heathrow
            .write_bar(
                0,
                offset::BMAC_START + bmac_reg::XIFC,
                AccessSize::U16,
                u64::from(bmac_bits::XIFC_TX_OUTPUT_ENABLE | bmac_bits::XIFC_XIF_LOOPBACK),
            )
            .unwrap();
        heathrow
            .write_bar(
                0,
                offset::BMAC_START + bmac_reg::TXCFG,
                AccessSize::U16,
                u64::from(bmac_bits::TXCFG_MAC_ENABLE),
            )
            .unwrap();
        heathrow
            .write_bar(
                0,
                offset::BMAC_START + bmac_reg::TXFIFOCSR,
                AccessSize::U16,
                u64::from(bmac_bits::TXFIFO_ENABLE),
            )
            .unwrap();

        // Populate a 60-byte broadcast Ethernet frame at 0x1000.
        let mut tx_frame = [0u8; 60];
        tx_frame[0..6].fill(0xFF);
        tx_frame[6..12].copy_from_slice(&DEFAULT_MAC_ADDRESS);
        tx_frame[12..14].copy_from_slice(&0x0806u16.to_be_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x1000), &tx_frame)
            .unwrap();

        // Build Ch 2 descriptor ring at 0x0200:
        //   0x0200: LOAD_QUAD (key=SYSTEM, 2 bytes) from 0xF301_1170 (BMAC CHIPID = 0x0001)
        //   0x0210: OUTPUT_LAST 60B from 0x1000
        //   0x0220: STOP
        let load_cmd = (u16::from(cmd::LOAD_QUAD) << 12) | (u16::from(key::SYSTEM) << 8);
        let mut d0 = [0u8; 16];
        d0[0..2].copy_from_slice(&2u16.to_le_bytes());
        d0[2..4].copy_from_slice(&load_cmd.to_le_bytes());
        d0[4..8].copy_from_slice(
            &(0xF300_0000u32 + (offset::BMAC_START + bmac_reg::CHIPID) as u32).to_le_bytes(),
        );
        ram.write_bytes(PhysAddr::from_u32(0x0200), &d0).unwrap();

        let out_cmd = u16::from(cmd::OUTPUT_LAST) << 12;
        let mut d1 = [0u8; 16];
        d1[0..2].copy_from_slice(&60u16.to_le_bytes());
        d1[2..4].copy_from_slice(&out_cmd.to_le_bytes());
        d1[4..8].copy_from_slice(&0x1000u32.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0210), &d1).unwrap();

        let mut d2 = [0u8; 16];
        d2[2..4].copy_from_slice(&(u16::from(cmd::STOP) << 12).to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0220), &d2).unwrap();

        let ch2 = offset::DBDMA_START + (dbdma_channel::BMAC_TX as u64) * 0x100;
        heathrow
            .write_bar(0, ch2 + dma_reg::COMMAND_PTR_LO, AccessSize::U32, 0x0200)
            .unwrap();
        let run_wake = u64::from(dma_status::RUN | dma_status::WAKE);
        heathrow
            .write_bar(
                0,
                ch2 + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                (run_wake << 16) | run_wake,
            )
            .unwrap();

        heathrow.tick(VirtTime::from_nanos(BMAC_TX_LATENCY_NS));

        let ch2_status = heathrow
            .read_bar(0, ch2 + dma_reg::CHANNEL_STATUS, AccessSize::U32)
            .unwrap() as u16;
        assert_eq!(ch2_status & dma_status::DEAD, 0);

        // Verify LOAD_QUAD wrote CHIPID (0x0001) into descriptor 0's cmdDep (+0x08).
        let mut cmd_dep = [0u8; 4];
        ram.read_bytes(PhysAddr::from_u32(0x0208), &mut cmd_dep)
            .unwrap();
        assert_eq!(u32::from_le_bytes(cmd_dep), 0x0001);
        assert_eq!(heathrow.bmac_handle().lock().unwrap().io_ops(), 1);
    }

    #[test]
    fn audio_out_dbdma_stop_and_flush_never_leave_flush_stuck() {
        let ram = Arc::new(TestRam::new(0x4000, 0));
        let irq = Arc::new(HeathrowIrq::new());
        let mut cfg = HeathrowConfig::minimal(irq);
        cfg.dma = Some(ram);
        let mut heathrow = Heathrow::new(cfg);

        let ch8 = offset::DBDMA_START + (dbdma_channel::AUDIO_OUT as u64) * 0x100;
        let set_run = (u64::from(dma_status::RUN) << 16) | u64::from(dma_status::RUN);
        heathrow
            .write_bar(0, ch8 + dma_reg::CHANNEL_CONTROL, AccessSize::U32, set_run)
            .unwrap();

        // Pause channel and issue FLUSH=1 (`IODBDMAFlush`): FLUSH must clear synchronously.
        let pause_and_flush = (u64::from(dma_status::PAUSE | dma_status::FLUSH) << 16)
            | u64::from(dma_status::PAUSE | dma_status::FLUSH);
        heathrow
            .write_bar(
                0,
                ch8 + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                pause_and_flush,
            )
            .unwrap();
        let st_paused = heathrow
            .read_bar(0, ch8 + dma_reg::CHANNEL_STATUS, AccessSize::U32)
            .unwrap() as u16;
        assert_eq!(st_paused & dma_status::FLUSH, 0);

        // Issue `IODBDMAStop` (`RUN=0, FLUSH=1` = 0xA000_2000): both ACTIVE and FLUSH clear.
        let stop_with_flush =
            (u64::from(dma_status::RUN | dma_status::FLUSH) << 16) | u64::from(dma_status::FLUSH);
        heathrow
            .write_bar(
                0,
                ch8 + dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                stop_with_flush,
            )
            .unwrap();
        let st_stopped = heathrow
            .read_bar(0, ch8 + dma_reg::CHANNEL_STATUS, AccessSize::U32)
            .unwrap() as u16;
        assert_eq!(st_stopped & (dma_status::ACTIVE | dma_status::FLUSH), 0);
    }

    #[test]
    fn bmac_rx_preserves_backend_frame_while_mac_disabled_and_delivers_on_enable() {
        use std::collections::VecDeque;
        use std::sync::Mutex;

        use crate::net::NetBackend;
        use crate::net::bmac::{bits as bmac_bits, reg as bmac_reg};

        struct FakeNet(Arc<Mutex<VecDeque<Vec<u8>>>>);
        impl NetBackend for FakeNet {
            fn send_frame(&mut self, _frame: &[u8]) {}
            fn try_recv_frame(&mut self) -> Option<Vec<u8>> {
                self.0.lock().unwrap().pop_front()
            }
            fn link_up(&self) -> bool {
                true
            }
        }

        let inbox = Arc::new(Mutex::new(VecDeque::new()));
        let ram = Arc::new(TestRam::new(0x4000, 0));
        let irq = Arc::new(HeathrowIrq::new());
        let mut cfg = HeathrowConfig::minimal(irq);
        cfg.dma = Some(ram.clone());
        cfg.net_backend = Box::new(FakeNet(Arc::clone(&inbox)));
        let mut heathrow = Heathrow::new(cfg);

        // Configure BMAC RX with MAC disabled (simulating polled driver between reads).
        heathrow
            .write_bar(
                0,
                offset::BMAC_START + bmac_reg::RXCFG,
                AccessSize::U16,
                u64::from(bmac_bits::RXCFG_PROMISC),
            )
            .unwrap();

        // Reply frame arrives while RXCFG_MAC_ENABLE == 0 and driver polls BMAC_STATUS / ticks.
        let mut frame = vec![0xFFu8; 64];
        frame[12] = 0x08;
        frame[13] = 0x00;
        frame[14] = 0x5A;
        inbox.lock().unwrap().push_back(frame);
        let _ = heathrow
            .read_bar(0, offset::BMAC_START + bmac_reg::STATUS, AccessSize::U32)
            .unwrap();
        heathrow.tick(VirtTime::from_nanos(2_000));
        assert_eq!(inbox.lock().unwrap().len(), 1);

        // Driver arms DBDMA Ch 3 first, then sets RXCFG_MAC_ENABLE = 1.
        let mut rx_d0 = [0u8; 16];
        rx_d0[0..2].copy_from_slice(&256u16.to_le_bytes());
        rx_d0[2..4].copy_from_slice(&(u16::from(cmd::INPUT_LAST) << 12).to_le_bytes());
        rx_d0[4..8].copy_from_slice(&0x1000u32.to_le_bytes());
        let mut stop_desc = [0u8; 16];
        stop_desc[2..4].copy_from_slice(&(u16::from(cmd::STOP) << 12).to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(0x0100), &rx_d0).unwrap();
        ram.write_bytes(PhysAddr::from_u32(0x0110), &stop_desc)
            .unwrap();
        let ch3 = offset::DBDMA_START + (dbdma_channel::BMAC_RX as u64) * 0x100;
        heathrow
            .write_bar(0, ch3 + dma_reg::COMMAND_PTR_LO, AccessSize::U32, 0x0100)
            .unwrap();
        let run = (u64::from(dma_status::RUN) << 16) | u64::from(dma_status::RUN);
        heathrow
            .write_bar(0, ch3 + dma_reg::CHANNEL_CONTROL, AccessSize::U32, run)
            .unwrap();
        assert_eq!(inbox.lock().unwrap().len(), 1);

        heathrow
            .write_bar(
                0,
                offset::BMAC_START + bmac_reg::RXCFG,
                AccessSize::U16,
                u64::from(bmac_bits::RXCFG_MAC_ENABLE | bmac_bits::RXCFG_PROMISC),
            )
            .unwrap();

        // Enabling RXCFG_MAC_ENABLE must immediately pull and DMA-deliver the queued frame.
        let mut dst = [0u8; 3];
        ram.read_bytes(PhysAddr::from_u32(0x100C), &mut dst)
            .unwrap();
        assert_eq!(dst, [0x08, 0x00, 0x5A]);
        assert!(inbox.lock().unwrap().is_empty());
    }
}
