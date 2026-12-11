//! End-to-end chipset bus integration tests exercising 60x big-endian accesses through
//! `Grackle` -> `PciBus` -> `Heathrow` -> `HeathrowIrq` / `Z8530` / `ViaCuda` / `HeathrowNvram`.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::{BusFault, BusResult, DmaBus, MmioDevice};
use rustyppc_core::endian::{self, AccessSize};
use rustyppc_core::irq::{CpuId, InterruptController};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_devices::adb::AdbBus;
use rustyppc_devices::bridge::grackle::{Grackle, GrackleWindow, PCI_MEM_BASE};
use rustyppc_devices::dma::dbdma::{
    CHANNEL_STRIDE, cmd as dma_cmd, cond as dma_cond, key as dma_key, reg as dma_reg,
    status as dma_status,
};
use rustyppc_devices::i2c::I2cBus;
use rustyppc_devices::i2c::spd::SdramSpdEeprom;
use rustyppc_devices::irq::heathrow::HeathrowIrq;
use rustyppc_devices::macio::heathrow::{
    HEATHROW_BAR0_SIZE, HEATHROW_PCI_ADDR, Heathrow, HeathrowConfig, dbdma_channel, offset,
};
use rustyppc_devices::pci::{CMD_BUS_MASTER, CMD_MEM_ENABLE, PciAddress};
use rustyppc_devices::pmu::cuda::DEFAULT_RTC_MAC_SECS;
use rustyppc_devices::pmu::via6522::{irq_bit, reg as via_reg};
use rustyppc_devices::pmu::{PowerSignal, PowerSink};
use rustyppc_devices::serial::{NullSerial, SerialBackend};
use rustyppc_devices::storage::MemoryBlock;
use rustyppc_devices::storage::apple_ide::{IdeDevice, reg as ide_reg};
use rustyppc_devices::storage::ata::{ATA_SECTOR_SIZE, AtaDisk};
use rustyppc_devices::storage::atapi::{ATAPI_SECTOR_SIZE, AtapiCdrom};

const HEATHROW_BAR0_ADDR: u32 = 0xF300_0000;

#[derive(Default)]
struct TestSerialState {
    rx: VecDeque<u8>,
    tx: Vec<u8>,
}

struct SharedSerial(Arc<Mutex<TestSerialState>>);

impl SerialBackend for SharedSerial {
    fn write_tx(&mut self, byte: u8) {
        self.0.lock().unwrap().tx.push(byte);
    }
    fn read_rx(&mut self) -> Option<u8> {
        self.0.lock().unwrap().rx.pop_front()
    }
    fn has_rx(&self) -> bool {
        !self.0.lock().unwrap().rx.is_empty()
    }
}

#[derive(Default)]
struct RecordingPowerSink {
    signals: Mutex<Vec<PowerSignal>>,
}

impl PowerSink for RecordingPowerSink {
    fn request(&self, signal: PowerSignal) {
        self.signals.lock().unwrap().push(signal);
    }
}

#[derive(Default)]
struct MemSnapshot {
    buf: Vec<u8>,
    pos: usize,
}

impl SnapshotWriter for MemSnapshot {
    fn write_u8(&mut self, v: u8) -> SnapshotResult<()> {
        self.buf.push(v);
        Ok(())
    }
    fn write_u16(&mut self, v: u16) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&v.to_le_bytes());
        Ok(())
    }
    fn write_u32(&mut self, v: u32) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&v.to_le_bytes());
        Ok(())
    }
    fn write_u64(&mut self, v: u64) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&v.to_le_bytes());
        Ok(())
    }
    fn write_i64(&mut self, v: i64) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&v.to_le_bytes());
        Ok(())
    }
    fn write_bool(&mut self, v: bool) -> SnapshotResult<()> {
        self.write_u8(u8::from(v))
    }
    fn write_bytes(&mut self, bytes: &[u8]) -> SnapshotResult<()> {
        self.write_u32(bytes.len() as u32)?;
        self.buf.extend_from_slice(bytes);
        Ok(())
    }
}

impl SnapshotReader for MemSnapshot {
    fn read_u8(&mut self) -> SnapshotResult<u8> {
        if self.pos >= self.buf.len() {
            return Err(SnapshotError::UnexpectedEof);
        }
        let b = self.buf[self.pos];
        self.pos += 1;
        Ok(b)
    }
    fn read_u16(&mut self) -> SnapshotResult<u16> {
        let b = [self.read_u8()?, self.read_u8()?];
        Ok(u16::from_le_bytes(b))
    }
    fn read_u32(&mut self) -> SnapshotResult<u32> {
        let b = [
            self.read_u8()?,
            self.read_u8()?,
            self.read_u8()?,
            self.read_u8()?,
        ];
        Ok(u32::from_le_bytes(b))
    }
    fn read_u64(&mut self) -> SnapshotResult<u64> {
        let mut b = [0u8; 8];
        self.read_exact(&mut b)?;
        Ok(u64::from_le_bytes(b))
    }
    fn read_i64(&mut self) -> SnapshotResult<i64> {
        let mut b = [0u8; 8];
        self.read_exact(&mut b)?;
        Ok(i64::from_le_bytes(b))
    }
    fn read_exact(&mut self, dst: &mut [u8]) -> SnapshotResult<()> {
        if self.pos + dst.len() > self.buf.len() {
            return Err(SnapshotError::UnexpectedEof);
        }
        dst.copy_from_slice(&self.buf[self.pos..self.pos + dst.len()]);
        self.pos += dst.len();
        Ok(())
    }
    fn read_bool(&mut self) -> SnapshotResult<bool> {
        Ok(self.read_u8()? != 0)
    }
    fn read_bytes(&mut self) -> SnapshotResult<Vec<u8>> {
        let len = self.read_u32()? as usize;
        if self.pos + len > self.buf.len() {
            return Err(SnapshotError::UnexpectedEof);
        }
        let slice = self.buf[self.pos..self.pos + len].to_vec();
        self.pos += len;
        Ok(slice)
    }
}

/// Issues a PCI config write from the 60x CPU big-endian perspective (`stwbrx`-swapped words).
fn cpu_pci_cfg_write_u32(
    cfg_addr: &mut GrackleWindow,
    cfg_data: &mut GrackleWindow,
    addr: PciAddress,
    reg: u8,
    pci_le_val: u32,
) {
    let encoded = addr.encode_config_addr(reg);
    cfg_addr
        .write(
            0xCF8,
            AccessSize::U32,
            endian::swap_for_size(u64::from(encoded), AccessSize::U32),
        )
        .unwrap();
    cfg_data
        .write(
            0xCFC,
            AccessSize::U32,
            endian::swap_for_size(u64::from(pci_le_val), AccessSize::U32),
        )
        .unwrap();
}

/// Issues a PCI config read from the 60x CPU big-endian perspective, returning host-native PCI LE.
fn cpu_pci_cfg_read_u32(
    cfg_addr: &mut GrackleWindow,
    cfg_data: &mut GrackleWindow,
    addr: PciAddress,
    reg: u8,
) -> u32 {
    let encoded = addr.encode_config_addr(reg);
    cfg_addr
        .write(
            0xCF8,
            AccessSize::U32,
            endian::swap_for_size(u64::from(encoded), AccessSize::U32),
        )
        .unwrap();
    let raw_be = cfg_data.read(0xCFC, AccessSize::U32).unwrap();
    endian::swap_for_size(raw_be, AccessSize::U32) as u32
}

fn bar0_offset(rel: u64) -> u64 {
    u64::from(HEATHROW_BAR0_ADDR) - PCI_MEM_BASE + rel
}

/// Reads a 32-bit PCI little-endian register inside Heathrow via `lwbrx`-equivalent 60x access.
fn heathrow_read_le32(pci_mem: &mut GrackleWindow, rel: u64) -> u32 {
    let raw_be = pci_mem.read(bar0_offset(rel), AccessSize::U32).unwrap();
    endian::swap_for_size(raw_be, AccessSize::U32) as u32
}

fn heathrow_write_le32(pci_mem: &mut GrackleWindow, rel: u64, val: u32) {
    pci_mem
        .write(
            bar0_offset(rel),
            AccessSize::U32,
            endian::swap_for_size(u64::from(val), AccessSize::U32),
        )
        .unwrap();
}

fn heathrow_read_u8(pci_mem: &mut GrackleWindow, rel: u64) -> u8 {
    pci_mem.read(bar0_offset(rel), AccessSize::U8).unwrap() as u8
}

fn heathrow_write_u8(pci_mem: &mut GrackleWindow, rel: u64, val: u8) {
    pci_mem
        .write(bar0_offset(rel), AccessSize::U8, u64::from(val))
        .unwrap();
}

fn via_offset(reg_idx: u8) -> u64 {
    offset::VIA1_START + (u64::from(reg_idx) << 9)
}

fn cuda_exchange_over_mmio_limit(
    grackle: &Grackle,
    pci_mem: &mut GrackleWindow,
    tx: &[u8],
    now: &mut VirtTime,
    max_rx: Option<usize>,
) -> Vec<u8> {
    const BIT_TREQ: u8 = 1 << 3;
    const BIT_TACK: u8 = 1 << 4;
    const BIT_TIP: u8 = 1 << 5;

    heathrow_write_u8(pci_mem, via_offset(via_reg::ACR), 0x1C);
    heathrow_write_u8(pci_mem, via_offset(via_reg::SR), tx[0]);
    let mut tack = BIT_TACK;
    heathrow_write_u8(pci_mem, via_offset(via_reg::ORB), tack);

    for &byte in &tx[1..] {
        *now = grackle.next_deadline(*now).expect("cuda tx deadline");
        grackle.tick(*now);
        assert_ne!(
            heathrow_read_u8(pci_mem, via_offset(via_reg::IFR)) & irq_bit::SR,
            0
        );
        heathrow_write_u8(pci_mem, via_offset(via_reg::SR), byte);
        tack ^= BIT_TACK;
        heathrow_write_u8(pci_mem, via_offset(via_reg::ORB), tack);
    }

    *now = grackle.next_deadline(*now).expect("cuda final tx deadline");
    grackle.tick(*now);
    heathrow_write_u8(pci_mem, via_offset(via_reg::ACR), 0x0C);
    heathrow_write_u8(pci_mem, via_offset(via_reg::ORB), BIT_TIP | BIT_TACK);

    *now = grackle.next_deadline(*now).expect("cuda reply ready");
    grackle.tick(*now);
    let _ = heathrow_read_u8(pci_mem, via_offset(via_reg::SR));
    assert_eq!(
        heathrow_read_u8(pci_mem, via_offset(via_reg::ORB)) & BIT_TREQ,
        0
    );

    let mut rx = Vec::new();
    tack = BIT_TACK;
    heathrow_write_u8(pci_mem, via_offset(via_reg::ORB), tack);
    loop {
        *now = grackle.next_deadline(*now).expect("cuda rx byte");
        grackle.tick(*now);
        rx.push(heathrow_read_u8(pci_mem, via_offset(via_reg::SR)));
        if (heathrow_read_u8(pci_mem, via_offset(via_reg::ORB)) & BIT_TREQ) != 0
            || max_rx.is_some_and(|limit| rx.len() >= limit)
        {
            break;
        }
        tack ^= BIT_TACK;
        heathrow_write_u8(pci_mem, via_offset(via_reg::ORB), tack);
    }

    heathrow_write_u8(pci_mem, via_offset(via_reg::ORB), BIT_TIP | BIT_TACK);
    *now = grackle.next_deadline(*now).expect("cuda read_done");
    grackle.tick(*now);
    let _ = heathrow_read_u8(pci_mem, via_offset(via_reg::SR));
    rx
}

fn cuda_exchange_over_mmio(
    grackle: &Grackle,
    pci_mem: &mut GrackleWindow,
    tx: &[u8],
    now: &mut VirtTime,
) -> Vec<u8> {
    cuda_exchange_over_mmio_limit(grackle, pci_mem, tx, now, None)
}

#[test]
fn grackle_pci_enum_heathrow_subdevices_irq_and_snapshot_roundtrip() {
    let irq = Arc::new(HeathrowIrq::new());
    let serial_a = Arc::new(Mutex::new(TestSerialState::default()));
    let power = Arc::new(RecordingPowerSink::default());

    let mut i2c_bus = I2cBus::new();
    assert!(i2c_bus.attach(0x50, Box::new(SdramSpdEeprom::for_pc100_dimm(64).unwrap())));

    let grackle = Grackle::new(64);
    let heathrow = Heathrow::new(HeathrowConfig {
        irq: Arc::clone(&irq),
        dma: None,
        serial_a: Box::new(SharedSerial(Arc::clone(&serial_a))),
        serial_b: Box::new(NullSerial),
        power_sink: Some(power.clone()),
        initial_rtc_mac_secs: DEFAULT_RTC_MAC_SECS,
        initial_nvram: None,
        initial_pram: None,
        i2c_bus,
        adb_bus: Arc::new(Mutex::new(AdbBus::new())),
        ide0_drives: [None, None],
        ide1_drives: [None, None],
        scsi_targets: std::array::from_fn(|_| None),
        floppy_media: None,
        davbus_codec: None,
        net_backend: Box::new(rustyppc_devices::net::NullNet),
        mac_address: rustyppc_devices::net::bmac::DEFAULT_MAC_ADDRESS,
        trace: Arc::new(rustyppc_debug::trace::NullTrace),
    });
    assert!(grackle.attach_device(HEATHROW_PCI_ADDR, Box::new(heathrow)));

    let mut cfg_addr = grackle.config_addr_window();
    let mut cfg_data = grackle.config_data_window();
    let mut pci_mem = grackle.pci_mem_window();

    // 1. PCI enumeration of Heathrow (00:10.0) and BAR0 sizing probe (512 KiB).
    assert_eq!(
        cpu_pci_cfg_read_u32(&mut cfg_addr, &mut cfg_data, HEATHROW_PCI_ADDR, 0x00),
        0x0010_106B
    );
    cpu_pci_cfg_write_u32(
        &mut cfg_addr,
        &mut cfg_data,
        HEATHROW_PCI_ADDR,
        0x10,
        0xFFFF_FFFF,
    );
    assert_eq!(
        cpu_pci_cfg_read_u32(&mut cfg_addr, &mut cfg_data, HEATHROW_PCI_ADDR, 0x10),
        !(HEATHROW_BAR0_SIZE - 1)
    );
    // Assign BAR0 = 0xF300_0000 and enable PCI Memory decode + Bus Master.
    cpu_pci_cfg_write_u32(
        &mut cfg_addr,
        &mut cfg_data,
        HEATHROW_PCI_ADDR,
        0x10,
        HEATHROW_BAR0_ADDR,
    );
    cpu_pci_cfg_write_u32(
        &mut cfg_addr,
        &mut cfg_data,
        HEATHROW_PCI_ADDR,
        0x04,
        u32::from(CMD_MEM_ENABLE | CMD_BUS_MASTER),
    );

    // 2. Feature Control Register (0x38) 60x BE <-> PCI LE roundtrip.
    heathrow_write_le32(&mut pci_mem, offset::FCR, 0x0000_0380);
    assert_eq!(heathrow_read_le32(&mut pci_mem, offset::FCR), 0x0000_0380);

    // 3. Strided NVRAM (0x60000..0x7FFFF, 16-byte stride).
    heathrow_write_u8(&mut pci_mem, offset::NVRAM_START + (0x123 << 4), 0x5A);
    assert_eq!(
        heathrow_read_u8(&mut pci_mem, offset::NVRAM_START + (0x123 << 4)),
        0x5A
    );

    // 4. ESCC Channel A via MacRISC (+0x13020/+0x13030) and Legacy (+0x12002/+0x12006) windows.
    heathrow_write_u8(&mut pci_mem, offset::ESCC_START + 0x20, 0x09); // WR9
    heathrow_write_u8(&mut pci_mem, offset::ESCC_START + 0x20, 0x08); // MIE
    heathrow_write_u8(&mut pci_mem, offset::ESCC_START + 0x20, 0x01); // WR1
    heathrow_write_u8(&mut pci_mem, offset::ESCC_START + 0x20, 0x10); // Rx Int Enable
    heathrow_write_u8(&mut pci_mem, offset::ESCC_START + 0x30, b'O');
    heathrow_write_u8(&mut pci_mem, offset::ESCC_LEGACY_START + 0x06, b'K');
    assert_eq!(serial_a.lock().unwrap().tx, b"OK");

    // Host RX arrives -> grackle.tick() polls ESCC -> raises Heathrow IRQ 15 (SCC_A).
    heathrow_write_le32(&mut pci_mem, 0x24, 1 << 15);
    serial_a.lock().unwrap().rx.push_back(b'!');
    let mut now = VirtTime::from_nanos(1_000);
    grackle.tick(now);
    assert!(irq.is_pending_for(CpuId(0)));
    assert_eq!(
        heathrow_read_u8(&mut pci_mem, offset::ESCC_START + 0x30),
        b'!'
    );
    assert_eq!(heathrow_read_le32(&mut pci_mem, 0x2C) & (1 << 15), 0);
    heathrow_write_le32(&mut pci_mem, 0x28, 1 << 15);
    assert!(!irq.is_pending_for(CpuId(0)));

    // 5. VIA1 (512-byte stride at 0x16000) + Cuda PRAM, RTC, and PowerOff.
    heathrow_write_u8(&mut pci_mem, via_offset(via_reg::ORB), 0x30);
    heathrow_write_u8(&mut pci_mem, via_offset(via_reg::DDRB), 0x30);
    heathrow_write_u8(
        &mut pci_mem,
        via_offset(via_reg::IER),
        irq_bit::ANY | irq_bit::SR,
    );
    assert_eq!(
        cuda_exchange_over_mmio(
            &grackle,
            &mut pci_mem,
            &[0x01, 0x0C, 0x00, 0x10, 0xFE],
            &mut now
        ),
        vec![0x01, 0x00, 0x0C]
    );
    assert_eq!(
        cuda_exchange_over_mmio(&grackle, &mut pci_mem, &[0x01, 0x07, 0x00, 0x10], &mut now),
        vec![0x01, 0x00, 0x07, 0xFE]
    );
    // Read SDRAM SPD bytes [2..=5] at 0xA0/0xA1 via streaming COMBINED_FORMAT_IIC (0x25) and
    // verify empty slot 0xA2/0xA3 returns Cuda I2C NACK error.
    assert_eq!(
        cuda_exchange_over_mmio_limit(
            &grackle,
            &mut pci_mem,
            &[0x01, 0x25, 0xA0, 0x02, 0xA1],
            &mut now,
            Some(7)
        ),
        vec![0x01, 0x00, 0x25, 0x04, 12, 9, 1]
    );
    assert_eq!(
        cuda_exchange_over_mmio(
            &grackle,
            &mut pci_mem,
            &[0x01, 0x25, 0xA2, 0x02, 0xA3],
            &mut now
        ),
        vec![0x02, 0x05, 0x01, 0x25]
    );
    assert_eq!(
        cuda_exchange_over_mmio(&grackle, &mut pci_mem, &[0x01, 0x0A], &mut now),
        vec![0x01, 0x00, 0x0A]
    );
    assert_eq!(*power.signals.lock().unwrap(), vec![PowerSignal::PowerOff]);

    // 6. Full Grackle + PCI bus + Heathrow snapshot save/restore roundtrip.
    let mut snap = MemSnapshot::default();
    cfg_addr.save_state(&mut snap).unwrap();

    // Mutate state across FCR, NVRAM, and PRAM, then restore from snapshot.
    heathrow_write_le32(&mut pci_mem, offset::FCR, 0xDEAD_BEEF);
    heathrow_write_u8(&mut pci_mem, offset::NVRAM_START + (0x123 << 4), 0x00);
    assert_eq!(
        cuda_exchange_over_mmio(
            &grackle,
            &mut pci_mem,
            &[0x01, 0x0C, 0x00, 0x10, 0x11],
            &mut now
        ),
        vec![0x01, 0x00, 0x0C]
    );

    cfg_addr
        .load_state(cfg_addr.snapshot_version(), &mut snap)
        .unwrap();
    assert_eq!(heathrow_read_le32(&mut pci_mem, offset::FCR), 0x0000_0380);
    assert_eq!(
        heathrow_read_u8(&mut pci_mem, offset::NVRAM_START + (0x123 << 4)),
        0x5A
    );
    assert_eq!(
        cuda_exchange_over_mmio(&grackle, &mut pci_mem, &[0x01, 0x07, 0x00, 0x10], &mut now),
        vec![0x01, 0x00, 0x07, 0xFE]
    );
}

struct TestDmaRam(Mutex<Vec<u8>>);

impl TestDmaRam {
    fn new(size: usize) -> Self {
        Self(Mutex::new(vec![0; size]))
    }
}

impl DmaBus for TestDmaRam {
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

fn write_dbdma_desc(ram: &TestDmaRam, pa: u32, req_count: u16, command: u16, buf_pa: u32) {
    let mut raw = [0u8; 16];
    raw[0..2].copy_from_slice(&req_count.to_le_bytes());
    raw[2..4].copy_from_slice(&command.to_le_bytes());
    raw[4..8].copy_from_slice(&buf_pa.to_le_bytes());
    ram.write_bytes(PhysAddr::from_u32(pa), &raw).unwrap();
}

#[test]
fn heathrow_ide0_ata_and_ide1_atapi_pio_and_dbdma_over_grackle() {
    let irq = Arc::new(HeathrowIrq::new());
    let ram = Arc::new(TestDmaRam::new(0x1_0000));

    let disk = AtaDisk::new(Box::new(MemoryBlock::new(
        16 * ATA_SECTOR_SIZE,
        ATA_SECTOR_SIZE as u32,
        false,
    )));
    let mut cd_bytes = vec![0u8; 4 * ATAPI_SECTOR_SIZE];
    for (i, b) in cd_bytes.iter_mut().enumerate() {
        *b = ((i * 5) ^ (i >> 7)) as u8;
    }
    let cdrom = AtapiCdrom::new(Some(Box::new(MemoryBlock::from_bytes(
        cd_bytes.clone(),
        ATAPI_SECTOR_SIZE as u32,
        true,
    ))));

    let grackle = Grackle::new(64);
    let mut cfg = HeathrowConfig::minimal(Arc::clone(&irq));
    cfg.dma = Some(Arc::clone(&ram) as Arc<dyn DmaBus>);
    cfg.ide0_drives = [Some(IdeDevice::Disk(disk)), None];
    cfg.ide1_drives = [Some(IdeDevice::Cdrom(cdrom)), None];
    assert!(grackle.attach_device(HEATHROW_PCI_ADDR, Box::new(Heathrow::new(cfg))));

    let mut cfg_addr = grackle.config_addr_window();
    let mut cfg_data = grackle.config_data_window();
    let mut pci_mem = grackle.pci_mem_window();

    cpu_pci_cfg_write_u32(
        &mut cfg_addr,
        &mut cfg_data,
        HEATHROW_PCI_ADDR,
        0x10,
        HEATHROW_BAR0_ADDR,
    );
    cpu_pci_cfg_write_u32(
        &mut cfg_addr,
        &mut cfg_data,
        HEATHROW_PCI_ADDR,
        0x04,
        u32::from(CMD_MEM_ENABLE | CMD_BUS_MASTER),
    );

    let mut now = VirtTime::ZERO;
    let advance_ide = |grackle: &Grackle, now: &mut VirtTime| {
        let deadline = grackle
            .next_deadline(*now)
            .expect("scheduled IDE completion deadline");
        assert!(deadline > *now);
        *now = deadline;
        grackle.set_now(*now);
        grackle.tick(*now);
    };

    // 1. IDE0 Master PIO IDENTIFY DEVICE via 60x BE -> Grackle -> Heathrow (+0x20000).
    heathrow_write_u8(
        &mut pci_mem,
        offset::IDE0_START + ide_reg::DEVICE_HEAD,
        0x00,
    );
    // Enable IDE0/IDE1 and their DBDMA IRQs (2, 3, 13, 14) in Heathrow low mask.
    heathrow_write_le32(
        &mut pci_mem,
        0x24,
        (1 << 2) | (1 << 3) | (1 << 13) | (1 << 14),
    );
    heathrow_write_u8(&mut pci_mem, offset::IDE0_START + ide_reg::STATUS_CMD, 0xEC);
    // Completion is deferred over virtual time (no synchronous IRQ before the deadline).
    assert_eq!(heathrow_read_le32(&mut pci_mem, 0x20) & (1 << 13), 0);
    assert_eq!(
        heathrow_read_u8(&mut pci_mem, offset::IDE0_START + ide_reg::STATUS_CMD),
        0x80
    );
    advance_ide(&grackle, &mut now);
    // Heathrow IRQ 13 (IDE0) is latched in EVENTS low bank once the command latency elapses.
    assert_ne!(heathrow_read_le32(&mut pci_mem, 0x20) & (1 << 13), 0);
    // Reading Status lowers IDE0's IRQ wire (LEVELS bit 13 -> 0); per-bit CLEAR clears EVENTS.
    assert_eq!(
        heathrow_read_u8(&mut pci_mem, offset::IDE0_START + ide_reg::STATUS_CMD),
        0x58
    );
    assert_eq!(heathrow_read_le32(&mut pci_mem, 0x2C) & (1 << 13), 0);
    heathrow_write_le32(&mut pci_mem, 0x28, 1 << 13);
    assert_eq!(heathrow_read_le32(&mut pci_mem, 0x20) & (1 << 13), 0);

    // Read 256 16-bit LE words via 60x lhbrx-style byte-swapped U16 reads.
    let mut identify = [0u8; 512];
    for w in 0..256 {
        let raw_be = pci_mem
            .read(
                bar0_offset(offset::IDE0_START + ide_reg::DATA),
                AccessSize::U16,
            )
            .unwrap();
        let word_le = endian::swap_for_size(raw_be, AccessSize::U16) as u16;
        identify[w * 2..w * 2 + 2].copy_from_slice(&word_le.to_le_bytes());
    }
    assert_eq!(identify[510], 0xA5);
    assert_eq!(identify.iter().fold(0u8, |a, &b| a.wrapping_add(b)), 0);

    // 2. IDE0 WRITE DMA + READ DMA via Heathrow DBDMA Ch 11 (0x08B00, IRQ 2) and IDE0 (IRQ 13).
    let mut sector_payload = vec![0u8; 2 * ATA_SECTOR_SIZE];
    for (i, b) in sector_payload.iter_mut().enumerate() {
        *b = (i.wrapping_mul(17) ^ 0x3C) as u8;
    }
    ram.write_bytes(PhysAddr::from_u32(0x2000), &sector_payload)
        .unwrap();
    let ch11_base = offset::DBDMA_START + (dbdma_channel::IDE0 as u64) * CHANNEL_STRIDE;
    let out_cmd = (u16::from(dma_cmd::OUTPUT_LAST) << 12)
        | (u16::from(dma_key::STREAM0) << 8)
        | (u16::from(dma_cond::ALWAYS) << 4);
    let in_cmd = (u16::from(dma_cmd::INPUT_LAST) << 12)
        | (u16::from(dma_key::STREAM0) << 8)
        | (u16::from(dma_cond::ALWAYS) << 4);
    let stop_cmd = u16::from(dma_cmd::STOP) << 12;

    write_dbdma_desc(&ram, 0x0100, 1024, out_cmd, 0x2000);
    write_dbdma_desc(&ram, 0x0110, 0, stop_cmd, 0);
    heathrow_write_le32(&mut pci_mem, ch11_base + dma_reg::COMMAND_PTR_LO, 0x0100);
    let run_wake = ((u32::from(dma_status::RUN) | u32::from(dma_status::WAKE)) << 16)
        | u32::from(dma_status::RUN);
    heathrow_write_le32(&mut pci_mem, ch11_base + dma_reg::CHANNEL_CONTROL, run_wake);

    heathrow_write_u8(&mut pci_mem, offset::IDE0_START + ide_reg::SECTOR_COUNT, 2);
    heathrow_write_u8(&mut pci_mem, offset::IDE0_START + ide_reg::SECTOR_NUMBER, 4);
    heathrow_write_u8(&mut pci_mem, offset::IDE0_START + ide_reg::CYL_LOW, 0);
    heathrow_write_u8(&mut pci_mem, offset::IDE0_START + ide_reg::CYL_HIGH, 0);
    heathrow_write_u8(
        &mut pci_mem,
        offset::IDE0_START + ide_reg::DEVICE_HEAD,
        0x40,
    );
    heathrow_write_u8(&mut pci_mem, offset::IDE0_START + ide_reg::STATUS_CMD, 0xCA);
    // DMA completion is deferred until the scheduled deadline fires.
    assert_eq!(
        heathrow_read_le32(&mut pci_mem, 0x20) & ((1 << 2) | (1 << 13)),
        0
    );
    advance_ide(&grackle, &mut now);

    // Both DBDMA Ch 11 (IRQ 2) and IDE0 (IRQ 13) fired on completion.
    let ev_low = heathrow_read_le32(&mut pci_mem, 0x20);
    assert_ne!(ev_low & (1 << 2), 0);
    assert_ne!(ev_low & (1 << 13), 0);
    heathrow_write_le32(&mut pci_mem, 0x28, (1 << 2) | (1 << 13));
    let _ = heathrow_read_u8(&mut pci_mem, offset::IDE0_START + ide_reg::STATUS_CMD);

    // Read those 2 sectors back via READ DMA into 0x3000.
    write_dbdma_desc(&ram, 0x0200, 1024, in_cmd, 0x3000);
    write_dbdma_desc(&ram, 0x0210, 0, stop_cmd, 0);
    heathrow_write_le32(
        &mut pci_mem,
        ch11_base + dma_reg::CHANNEL_CONTROL,
        u32::from(dma_status::RUN) << 16,
    );
    heathrow_write_le32(&mut pci_mem, ch11_base + dma_reg::COMMAND_PTR_LO, 0x0200);
    heathrow_write_u8(&mut pci_mem, offset::IDE0_START + ide_reg::SECTOR_COUNT, 2);
    heathrow_write_u8(&mut pci_mem, offset::IDE0_START + ide_reg::SECTOR_NUMBER, 4);
    heathrow_write_u8(
        &mut pci_mem,
        offset::IDE0_START + ide_reg::DEVICE_HEAD,
        0x40,
    );
    heathrow_write_u8(&mut pci_mem, offset::IDE0_START + ide_reg::STATUS_CMD, 0xC8);
    // Starting DBDMA AFTER writing IDE command also completes at the scheduled deadline.
    heathrow_write_le32(&mut pci_mem, ch11_base + dma_reg::CHANNEL_CONTROL, run_wake);
    advance_ide(&grackle, &mut now);

    let mut read_back = vec![0u8; 1024];
    ram.read_bytes(PhysAddr::from_u32(0x3000), &mut read_back)
        .unwrap();
    assert_eq!(read_back, sector_payload);

    // 3. IDE1 ATAPI CD-ROM READ(10) via DBDMA Ch 12 (0x08C00, IRQ 3) and IDE1 (IRQ 14).
    assert_eq!(
        heathrow_read_u8(&mut pci_mem, offset::IDE1_START + ide_reg::CYL_LOW),
        0x14
    );
    assert_eq!(
        heathrow_read_u8(&mut pci_mem, offset::IDE1_START + ide_reg::CYL_HIGH),
        0xEB
    );
    let ch12_base = offset::DBDMA_START + (dbdma_channel::IDE1 as u64) * CHANNEL_STRIDE;
    write_dbdma_desc(&ram, 0x0300, ATAPI_SECTOR_SIZE as u16, in_cmd, 0x4000);
    write_dbdma_desc(&ram, 0x0310, 0, stop_cmd, 0);
    heathrow_write_le32(&mut pci_mem, ch12_base + dma_reg::COMMAND_PTR_LO, 0x0300);
    heathrow_write_le32(&mut pci_mem, ch12_base + dma_reg::CHANNEL_CONTROL, run_wake);

    heathrow_write_u8(
        &mut pci_mem,
        offset::IDE1_START + ide_reg::ERROR_FEATURES,
        0x01,
    ); // DMA
    heathrow_write_u8(&mut pci_mem, offset::IDE1_START + ide_reg::CYL_LOW, 0xFE);
    heathrow_write_u8(&mut pci_mem, offset::IDE1_START + ide_reg::CYL_HIGH, 0xFF);
    heathrow_write_u8(&mut pci_mem, offset::IDE1_START + ide_reg::STATUS_CMD, 0xA0);

    // Write 12-byte READ(10) CDB for LBA 2, 1 block (2048 bytes).
    let mut cdb = [0u8; 12];
    cdb[0] = 0x28;
    cdb[2..6].copy_from_slice(&2u32.to_be_bytes());
    cdb[7..9].copy_from_slice(&1u16.to_be_bytes());
    for &pair in cdb.as_chunks::<2>().0 {
        let word_le = u16::from_le_bytes(pair);
        pci_mem
            .write(
                bar0_offset(offset::IDE1_START + ide_reg::DATA),
                AccessSize::U16,
                endian::swap_for_size(u64::from(word_le), AccessSize::U16),
            )
            .unwrap();
    }
    advance_ide(&grackle, &mut now);
    let ev_cd = heathrow_read_le32(&mut pci_mem, 0x20);
    assert_ne!(ev_cd & (1 << 3), 0);
    assert_ne!(ev_cd & (1 << 14), 0);
    let mut cd_read = vec![0u8; ATAPI_SECTOR_SIZE];
    ram.read_bytes(PhysAddr::from_u32(0x4000), &mut cd_read)
        .unwrap();
    assert_eq!(
        cd_read,
        cd_bytes[2 * ATAPI_SECTOR_SIZE..3 * ATAPI_SECTOR_SIZE]
    );

    // 4. Snapshot roundtrip preserves IDE timing/controller registers.
    heathrow_write_le32(
        &mut pci_mem,
        offset::IDE0_START + ide_reg::TIMING_CONFIG,
        0x1234_5678,
    );
    let mut snap = MemSnapshot::default();
    cfg_addr.save_state(&mut snap).unwrap();
    heathrow_write_le32(
        &mut pci_mem,
        offset::IDE0_START + ide_reg::TIMING_CONFIG,
        0x0000_0000,
    );
    cfg_addr
        .load_state(cfg_addr.snapshot_version(), &mut snap)
        .unwrap();
    assert_eq!(
        heathrow_read_le32(&mut pci_mem, offset::IDE0_START + ide_reg::TIMING_CONFIG),
        0x1234_5678
    );
}
