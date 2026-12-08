//! End-to-end synthetic PowerPC ROM boot test on the real `apple.gossamer-rev-bc` board.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use rustyppc_core::irq::CpuId;
use rustyppc_core::snapshot::{SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter};
use rustyppc_cpu::cpu::{Cpu, StepStatus};
use rustyppc_devices::serial::SerialBackend;
use rustyppc_machine::boards::gossamer::{GOSSAMER_ID, GOSSAMER_ROM_SIZE};
use rustyppc_machine::boards::register_default_boards;
use rustyppc_machine::catalog::device::DeviceCatalog;
use rustyppc_machine::machine::{BuildResources, MachineFactory};
use rustyppc_machine::spec::MachineSpec;

#[derive(Default)]
struct CaptureSerial {
    rx: VecDeque<u8>,
    tx: Vec<u8>,
}

struct SharedSerial(Arc<Mutex<CaptureSerial>>);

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
struct MemSnap {
    data: Vec<u8>,
    pos: usize,
}

impl SnapshotWriter for MemSnap {
    fn write_bool(&mut self, v: bool) -> SnapshotResult<()> {
        self.write_u8(u8::from(v))
    }
    fn write_u8(&mut self, v: u8) -> SnapshotResult<()> {
        self.data.push(v);
        Ok(())
    }
    fn write_u16(&mut self, v: u16) -> SnapshotResult<()> {
        self.data.extend_from_slice(&v.to_le_bytes());
        Ok(())
    }
    fn write_u32(&mut self, v: u32) -> SnapshotResult<()> {
        self.data.extend_from_slice(&v.to_le_bytes());
        Ok(())
    }
    fn write_u64(&mut self, v: u64) -> SnapshotResult<()> {
        self.data.extend_from_slice(&v.to_le_bytes());
        Ok(())
    }
    fn write_i64(&mut self, v: i64) -> SnapshotResult<()> {
        self.data.extend_from_slice(&v.to_le_bytes());
        Ok(())
    }
    fn write_bytes(&mut self, data: &[u8]) -> SnapshotResult<()> {
        self.write_u32(data.len() as u32)?;
        self.data.extend_from_slice(data);
        Ok(())
    }
}

impl SnapshotReader for MemSnap {
    fn read_bool(&mut self) -> SnapshotResult<bool> {
        Ok(self.read_u8()? != 0)
    }
    fn read_u8(&mut self) -> SnapshotResult<u8> {
        if self.pos >= self.data.len() {
            return Err(SnapshotError::UnexpectedEof);
        }
        let b = self.data[self.pos];
        self.pos += 1;
        Ok(b)
    }
    fn read_u16(&mut self) -> SnapshotResult<u16> {
        let mut b = [0u8; 2];
        self.read_exact(&mut b)?;
        Ok(u16::from_le_bytes(b))
    }
    fn read_u32(&mut self) -> SnapshotResult<u32> {
        let mut b = [0u8; 4];
        self.read_exact(&mut b)?;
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
        if self.pos + dst.len() > self.data.len() {
            return Err(SnapshotError::UnexpectedEof);
        }
        dst.copy_from_slice(&self.data[self.pos..self.pos + dst.len()]);
        self.pos += dst.len();
        Ok(())
    }
    fn read_bytes(&mut self) -> SnapshotResult<Vec<u8>> {
        let len = self.read_u32()? as usize;
        let mut out = vec![0u8; len];
        self.read_exact(&mut out)?;
        Ok(out)
    }
}

// Minimal 32-bit PowerPC instruction encoders for synthetic ROM construction.
fn lis(rd: u32, imm: u16) -> u32 {
    (15 << 26) | (rd << 21) | u32::from(imm)
}
fn ori(ra: u32, rs: u32, imm: u16) -> u32 {
    (24 << 26) | (rs << 21) | (ra << 16) | u32::from(imm)
}
fn lwz(rd: u32, ra: u32, disp: i16) -> u32 {
    (32 << 26) | (rd << 21) | (ra << 16) | (disp as u16 as u32)
}
fn lbz(rd: u32, ra: u32, disp: i16) -> u32 {
    (34 << 26) | (rd << 21) | (ra << 16) | (disp as u16 as u32)
}
fn stb(rs: u32, ra: u32, disp: i16) -> u32 {
    (38 << 26) | (rs << 21) | (ra << 16) | (disp as u16 as u32)
}
fn lwbrx(rd: u32, ra: u32, rb: u32) -> u32 {
    (31 << 26) | (rd << 21) | (ra << 16) | (rb << 11) | (534 << 1)
}
fn stwbrx(rs: u32, ra: u32, rb: u32) -> u32 {
    (31 << 26) | (rs << 21) | (ra << 16) | (rb << 11) | (662 << 1)
}
fn mtspr(spr: u32, rs: u32) -> u32 {
    let spr_enc = ((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F);
    (31 << 26) | (rs << 21) | (spr_enc << 11) | (467 << 1)
}
fn mtmsr(rs: u32) -> u32 {
    (31 << 26) | (rs << 21) | (146 << 1)
}
fn b_self() -> u32 {
    18 << 26 // branch to self (delta 0)
}

fn load_u32(out: &mut Vec<u32>, reg: u32, val: u32) {
    out.push(lis(reg, (val >> 16) as u16));
    out.push(ori(reg, reg, (val & 0xFFFF) as u16));
}

fn write_code(rom: &mut [u8], rom_offset: usize, insns: &[u32]) {
    for (i, &word) in insns.iter().enumerate() {
        let pos = rom_offset + i * 4;
        rom[pos..pos + 4].copy_from_slice(&word.to_be_bytes());
    }
}

fn build_synthetic_gossamer_rom() -> Arc<[u8]> {
    let mut rom = vec![0u8; GOSSAMER_ROM_SIZE];
    // 0xFFF0_0100 maps to ROM offset 0x0030_0100 (ROM base is 0xFFC0_0000).
    let mut reset = Vec::new();

    // 1. Probe unpopulated RAM at 0x0400_0000 (past 32 MiB) -> r20 must float to 0xFFFF_FFFF.
    load_u32(&mut reset, 3, 0x0400_0000);
    reset.push(lwz(20, 3, 0));

    // 2. Enumerate Heathrow at PCI 00:10.0 via Grackle CONFIG_ADDR (0xFEC0_0CF8) / CONFIG_DATA (0xFEE0_0CFC).
    load_u32(&mut reset, 4, 0xFEC0_0CF8);
    load_u32(&mut reset, 5, 0xFEE0_0CFC);
    load_u32(&mut reset, 6, 0x8000_8000); // 00:10.0 reg 0x00
    reset.push(stwbrx(6, 0, 4));
    reset.push(lwbrx(21, 0, 5)); // r21 = 0x0010_106B

    // Program Heathrow BAR0 = 0xF300_0000 and enable MEM + BUS_MASTER.
    load_u32(&mut reset, 6, 0x8000_8010);
    load_u32(&mut reset, 7, 0xF300_0000);
    reset.push(stwbrx(6, 0, 4));
    reset.push(stwbrx(7, 0, 5));
    load_u32(&mut reset, 6, 0x8000_8004);
    load_u32(&mut reset, 7, 0x0000_0006);
    reset.push(stwbrx(6, 0, 4));
    reset.push(stwbrx(7, 0, 5));

    // 3. Emit "0 > " over Heathrow MacRISC ESCC Channel A Data (0xF301_3030).
    load_u32(&mut reset, 8, 0xF301_3030);
    for &ch in b"0 > " {
        reset.push(ori(9, 0, u16::from(ch)));
        reset.push(stb(9, 8, 0));
    }

    // 4. Write & read back Heathrow strided NVRAM byte 0x10 (0xF306_0100) into r22.
    load_u32(&mut reset, 8, 0xF306_0100);
    reset.push(ori(9, 0, 0x5A));
    reset.push(stb(9, 8, 0));
    reset.push(lbz(22, 8, 0));

    // 5. Enable Heathrow IRQ 18 (VIA_CUDA) in Low Mask (0xF300_0024).
    load_u32(&mut reset, 8, 0xF300_0024);
    load_u32(&mut reset, 9, 1 << 18);
    reset.push(stwbrx(9, 0, 8));

    // Enable VIA1 T1 interrupt (IER = 0xC0) and arm T1 one-shot for 20 VIA ticks (~25.5 us).
    load_u32(&mut reset, 8, 0xF301_6000);
    reset.push(ori(9, 0, 0xC0));
    reset.push(stb(9, 8, 0x0E << 9)); // IER
    reset.push(ori(9, 0, 20));
    reset.push(stb(9, 8, 0x04 << 9)); // T1C-L
    reset.push(ori(9, 0, 0));
    reset.push(stb(9, 8, 0x05 << 9)); // T1C-H (starts countdown)

    // Enter low-power NAP (HID0[NAP] = bit 9 MSB-0 = 1 << 22; MSR[POW | EE | IP] = 0x0004_8040).
    load_u32(&mut reset, 9, 1 << (31 - 9));
    reset.push(mtspr(1008, 9)); // HID0
    load_u32(&mut reset, 9, 0x0004_8040); // POW | EE | IP
    reset.push(mtmsr(9));
    reset.push(b_self());

    write_code(&mut rom, 0x0030_0100, &reset);

    // External Interrupt handler at 0xFFF0_0500 (ROM offset 0x0030_0500):
    // Clear VIA1 T1 IRQ by reading T1C-L, set r23 = 0x1337, and loop cleanly.
    let mut irq_handler = Vec::new();
    load_u32(&mut irq_handler, 8, 0xF301_6000);
    irq_handler.push(lbz(9, 8, 0x04 << 9)); // read T1C-L -> clears IFR[6] and lowers IRQ 18
    irq_handler.push(ori(23, 0, 0x1337));
    irq_handler.push(b_self());

    write_code(&mut rom, 0x0030_0500, &irq_handler);
    Arc::from(rom)
}

#[test]
fn gossamer_board_boots_synthetic_rom_prints_serial_wakes_on_via1_and_snapshots() {
    let mut factory = MachineFactory::new();
    register_default_boards(&mut factory);
    let devices = DeviceCatalog::new();

    let mut spec = MachineSpec::new(GOSSAMER_ID.0, "mpc750");
    spec.dimm_mib = vec![32, 0, 0];
    spec.rom_size_bytes = Some(GOSSAMER_ROM_SIZE);

    let rom = build_synthetic_gossamer_rom();
    let serial_state = Arc::new(Mutex::new(CaptureSerial::default()));
    let resources = BuildResources::with_rom(Arc::clone(&rom))
        .with_serial(0, Box::new(SharedSerial(Arc::clone(&serial_state))));

    let mut board = factory.build(&spec, &devices, resources).unwrap();
    assert_eq!(board.machine_id(), GOSSAMER_ID);

    // Step until CPU enters NAP idle (waiting for VIA1 Timer 1 interrupt).
    let mut entered_idle = false;
    for _ in 0..200 {
        let out = board.step_one();
        assert_ne!(out.status, StepStatus::Checkstop);
        if out.status == StepStatus::Idle {
            entered_idle = true;
            break;
        }
    }
    assert!(
        entered_idle,
        "CPU should enter NAP idle after arming VIA1 T1"
    );
    assert_eq!(serial_state.lock().unwrap().tx, b"0 > ");

    // Fast-forward virtual time to VIA1 Timer 1 deadline -> wakes CPU into 0xFFF0_0500.
    let wakeup = board
        .next_wakeup()
        .expect("VIA1 Timer 1 wakeup deadline must be scheduled");
    assert!(wakeup > board.now());
    board.advance_idle(wakeup);

    for _ in 0..20 {
        let out = board.step_one();
        assert_ne!(out.status, StepStatus::Checkstop);
    }

    let Cpu::Ppc32(core) = board.cpu(CpuId(0)).unwrap();
    assert_eq!(core.state().gpr[20], 0xFFFF_FFFF); // unpopulated RAM bus float
    assert_eq!(core.state().gpr[21], 0x0010_106B); // Heathrow PCI Vendor/Device ID
    assert_eq!(core.state().gpr[22], 0x5A); // Heathrow strided NVRAM byte
    assert_eq!(core.state().gpr[23], 0x1337); // External IRQ 18 handler executed

    // Verify full GossamerBoard snapshot roundtrip into a fresh instance.
    let mut snap = MemSnap::default();
    let ver = board.snapshot_version();
    board.save_state(&mut snap).unwrap();

    let mut restored = factory
        .build(&spec, &devices, BuildResources::with_rom(rom))
        .unwrap();
    restored.load_state(ver, &mut snap).unwrap();
    assert_eq!(snap.pos, snap.data.len());
    assert_eq!(restored.now(), board.now());

    let Cpu::Ppc32(core_a) = board.cpu(CpuId(0)).unwrap();
    let Cpu::Ppc32(core_b) = restored.cpu(CpuId(0)).unwrap();
    assert_eq!(core_b.state(), core_a.state());
}
