//! End-to-end chipset bus integration tests exercising 60x big-endian accesses through
//! `Grackle` -> `PciBus` -> `Heathrow` -> `HeathrowIrq` / `Z8530` / `ViaCuda` / `HeathrowNvram`.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use rustyppc_core::bus::MmioDevice;
use rustyppc_core::endian::{self, AccessSize};
use rustyppc_core::irq::{CpuId, InterruptController};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_devices::adb::AdbBus;
use rustyppc_devices::bridge::grackle::{Grackle, GrackleWindow, PCI_MEM_BASE};
use rustyppc_devices::i2c::I2cBus;
use rustyppc_devices::i2c::spd::SdramSpdEeprom;
use rustyppc_devices::irq::heathrow::HeathrowIrq;
use rustyppc_devices::macio::heathrow::{
    HEATHROW_BAR0_SIZE, HEATHROW_PCI_ADDR, Heathrow, HeathrowConfig, offset,
};
use rustyppc_devices::pci::{CMD_BUS_MASTER, CMD_MEM_ENABLE, PciAddress};
use rustyppc_devices::pmu::cuda::DEFAULT_RTC_MAC_SECS;
use rustyppc_devices::pmu::via6522::{irq_bit, reg as via_reg};
use rustyppc_devices::pmu::{PowerSignal, PowerSink};
use rustyppc_devices::serial::{NullSerial, SerialBackend};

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
        serial_a: Box::new(SharedSerial(Arc::clone(&serial_a))),
        serial_b: Box::new(NullSerial),
        power_sink: Some(power.clone()),
        initial_rtc_mac_secs: DEFAULT_RTC_MAC_SECS,
        initial_nvram: None,
        initial_pram: None,
        i2c_bus,
        adb_bus: Arc::new(Mutex::new(AdbBus::new())),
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
