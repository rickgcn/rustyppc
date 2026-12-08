#![allow(dead_code)]

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::{BusFault, BusResult, MemoryBus};
use rustyppc_core::irq::{CpuId, InterruptController, IrqId};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_cpu::cpu::{Cpu, StepStatus};
use rustyppc_cpu::ppc::{Ppc32Cpu, mpc750, spr};

/// Physical memory window backed by a flat big-endian byte buffer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Region {
    pub base: u32,
    pub data: Vec<u8>,
}

impl Region {
    pub fn new(base: u32, size: usize) -> Self {
        Self {
            base,
            data: vec![0; size],
        }
    }

    fn slice(&self, addr: u32, len: usize) -> Option<&[u8]> {
        let offset = usize::try_from(addr.checked_sub(self.base)?).ok()?;
        let end = offset.checked_add(len)?;
        self.data.get(offset..end)
    }

    fn slice_mut(&mut self, addr: u32, len: usize) -> Option<&mut [u8]> {
        let offset = usize::try_from(addr.checked_sub(self.base)?).ok()?;
        let end = offset.checked_add(len)?;
        self.data.get_mut(offset..end)
    }
}

/// Multi-window flat memory bus for end-to-end 32-bit `PowerPC` integration tests.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TestBus {
    pub regions: Vec<Region>,
}

impl TestBus {
    /// Creates a bus with low RAM at `0x0000_0000` and a reset ROM window at `0xFFF0_0000`.
    pub fn new_ram_and_rom(ram_size: usize, rom_size: usize) -> Self {
        Self {
            regions: vec![
                Region::new(0x0000_0000, ram_size),
                Region::new(0xFFF0_0000, rom_size),
            ],
        }
    }

    pub fn load_words(&mut self, base_pa: u32, words: &[u32]) {
        for (i, &word) in words.iter().enumerate() {
            let pa = base_pa.wrapping_add((i as u32) * 4);
            self.write_be32(pa, word);
        }
    }

    pub fn read_be32(&self, pa: u32) -> u32 {
        let bytes = self.find_slice(pa, 4).expect("unmapped read_be32");
        u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
    }

    pub fn read_be64(&self, pa: u32) -> u64 {
        let bytes = self.find_slice(pa, 8).expect("unmapped read_be64");
        u64::from_be_bytes([
            bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
        ])
    }

    pub fn write_be32(&mut self, pa: u32, val: u32) {
        let bytes = self.find_slice_mut(pa, 4).expect("unmapped write_be32");
        bytes.copy_from_slice(&val.to_be_bytes());
    }

    pub fn write_be64(&mut self, pa: u32, val: u64) {
        let bytes = self.find_slice_mut(pa, 8).expect("unmapped write_be64");
        bytes.copy_from_slice(&val.to_be_bytes());
    }

    pub fn read_bytes(&self, pa: u32, len: usize) -> Vec<u8> {
        self.find_slice(pa, len)
            .expect("unmapped read_bytes")
            .to_vec()
    }

    fn find_slice(&self, pa: u32, len: usize) -> Option<&[u8]> {
        self.regions.iter().find_map(|r| r.slice(pa, len))
    }

    fn find_slice_mut(&mut self, pa: u32, len: usize) -> Option<&mut [u8]> {
        self.regions.iter_mut().find_map(|r| r.slice_mut(pa, len))
    }
}

impl MemoryBus for TestBus {
    fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8> {
        self.find_slice(addr.as_u32(), 1)
            .map(|b| b[0])
            .ok_or(BusFault::Unmapped)
    }

    fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16> {
        self.find_slice(addr.as_u32(), 2)
            .map(|b| u16::from_be_bytes([b[0], b[1]]))
            .ok_or(BusFault::Unmapped)
    }

    fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
        self.find_slice(addr.as_u32(), 4)
            .map(|b| u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
            .ok_or(BusFault::Unmapped)
    }

    fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64> {
        self.find_slice(addr.as_u32(), 8)
            .map(|b| u64::from_be_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
            .ok_or(BusFault::Unmapped)
    }

    fn write_u8(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
        let dst = self
            .find_slice_mut(addr.as_u32(), 1)
            .ok_or(BusFault::Unmapped)?;
        dst[0] = val;
        Ok(())
    }

    fn write_u16(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
        let dst = self
            .find_slice_mut(addr.as_u32(), 2)
            .ok_or(BusFault::Unmapped)?;
        dst.copy_from_slice(&val.to_be_bytes());
        Ok(())
    }

    fn write_u32(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
        let dst = self
            .find_slice_mut(addr.as_u32(), 4)
            .ok_or(BusFault::Unmapped)?;
        dst.copy_from_slice(&val.to_be_bytes());
        Ok(())
    }

    fn write_u64(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
        let dst = self
            .find_slice_mut(addr.as_u32(), 8)
            .ok_or(BusFault::Unmapped)?;
        dst.copy_from_slice(&val.to_be_bytes());
        Ok(())
    }
}

/// Minimal interrupt controller for integration tests.
#[derive(Debug, Default, Clone)]
pub struct TestIrq {
    pub pending: bool,
}

impl Snapshotable for TestIrq {
    fn snapshot_id(&self) -> &'static str {
        "test.irq"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_bool(self.pending)
    }

    fn load_state(&mut self, _version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.pending = reader.read_bool()?;
        Ok(())
    }
}

impl InterruptController for TestIrq {
    fn is_pending_for(&self, _cpu: CpuId) -> bool {
        self.pending
    }

    fn acknowledge(&mut self, _cpu: CpuId) -> Option<IrqId> {
        None
    }

    fn reset(&mut self, _hard: bool) {
        self.pending = false;
    }
}

/// In-memory snapshot stream implementing [`SnapshotWriter`] and [`SnapshotReader`].
#[derive(Debug, Default)]
pub struct MemSnapshot {
    buf: Vec<u8>,
    pos: usize,
}

impl MemSnapshot {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_exhausted(&self) -> bool {
        self.pos == self.buf.len()
    }
}

impl SnapshotWriter for MemSnapshot {
    fn write_bool(&mut self, val: bool) -> SnapshotResult<()> {
        self.write_u8(u8::from(val))
    }

    fn write_u8(&mut self, val: u8) -> SnapshotResult<()> {
        self.buf.push(val);
        Ok(())
    }

    fn write_u16(&mut self, val: u16) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }

    fn write_u32(&mut self, val: u32) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }

    fn write_u64(&mut self, val: u64) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }

    fn write_i64(&mut self, val: i64) -> SnapshotResult<()> {
        self.buf.extend_from_slice(&val.to_le_bytes());
        Ok(())
    }

    fn write_bytes(&mut self, data: &[u8]) -> SnapshotResult<()> {
        self.write_u32(data.len() as u32)?;
        self.buf.extend_from_slice(data);
        Ok(())
    }
}

impl SnapshotReader for MemSnapshot {
    fn read_bool(&mut self) -> SnapshotResult<bool> {
        match self.read_u8()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(SnapshotError::CorruptData("invalid bool")),
        }
    }

    fn read_u8(&mut self) -> SnapshotResult<u8> {
        let mut b = [0u8; 1];
        self.read_exact(&mut b)?;
        Ok(b[0])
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
        let end = self
            .pos
            .checked_add(dst.len())
            .ok_or(SnapshotError::UnexpectedEof)?;
        let slice = self
            .buf
            .get(self.pos..end)
            .ok_or(SnapshotError::UnexpectedEof)?;
        dst.copy_from_slice(slice);
        self.pos = end;
        Ok(())
    }

    fn read_bytes(&mut self) -> SnapshotResult<Vec<u8>> {
        let len = self.read_u32()? as usize;
        let mut out = vec![0u8; len];
        self.read_exact(&mut out)?;
        Ok(out)
    }
}

pub fn new_mpc750() -> Cpu {
    Cpu::ppc32(Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0))
}

pub fn ppc32_ref(cpu: &Cpu) -> &Ppc32Cpu {
    match cpu {
        Cpu::Ppc32(core) => core,
    }
}

pub fn ppc32_mut(cpu: &mut Cpu) -> &mut Ppc32Cpu {
    match cpu {
        Cpu::Ppc32(core) => core,
    }
}

/// Steps `cpu` until `pc == stop_pc`, panicking with register diagnostics if `max_steps` is reached.
pub fn run_until_pc(
    cpu: &mut Cpu,
    bus: &mut TestBus,
    irq: &TestIrq,
    stop_pc: u32,
    max_steps: usize,
) -> usize {
    for step in 0..max_steps {
        if ppc32_ref(cpu).state().pc == stop_pc {
            return step;
        }
        let status = cpu.step(bus, irq);
        assert!(
            matches!(status, StepStatus::Retired { .. }),
            "unexpected step status {status:?} at step {step}, PC={:#010X}",
            ppc32_ref(cpu).state().pc
        );
    }
    let st = ppc32_ref(cpu).state();
    panic!(
        "did not reach stop_pc {stop_pc:#010X} within {max_steps} steps \
         (PC={:#010X}, MSR={:#010X}, LR={:#010X}, SRR0={:#010X}, SRR1={:#010X}, \
         DAR={:#010X}, DSISR={:#010X}, r3={:#010X}, r4={:#010X})",
        st.pc, st.msr, st.lr, st.srr0, st.srr1, st.dar, st.dsisr, st.gpr[3], st.gpr[4]
    );
}

/// Minimal 32-bit `PowerPC` instruction emitter for readable synthetic integration programs.
pub struct Asm {
    origin: u32,
    words: Vec<u32>,
}

impl Asm {
    pub fn new(origin: u32) -> Self {
        Self {
            origin,
            words: Vec::new(),
        }
    }

    pub fn pc(&self) -> u32 {
        self.origin.wrapping_add((self.words.len() as u32) * 4)
    }

    pub fn words(&self) -> &[u32] {
        &self.words
    }

    pub fn load_into(&self, bus: &mut TestBus) {
        bus.load_words(self.origin, &self.words);
    }

    pub fn emit(&mut self, word: u32) -> usize {
        let idx = self.words.len();
        self.words.push(word);
        idx
    }

    pub fn placeholder(&mut self) -> usize {
        self.emit(0x6000_0000)
    }

    // --- D-form helpers ---
    fn d(op: u32, rd: u32, ra: u32, simm: i16) -> u32 {
        (op << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | u32::from(simm as u16)
    }

    fn du(op: u32, rs: u32, ra: u32, uimm: u16) -> u32 {
        (op << 26) | ((rs & 31) << 21) | ((ra & 31) << 16) | u32::from(uimm)
    }

    fn x(op: u32, d: u32, a: u32, b: u32, xo: u32, rc: bool) -> u32 {
        (op << 26)
            | ((d & 31) << 21)
            | ((a & 31) << 16)
            | ((b & 31) << 11)
            | ((xo & 0x3FF) << 1)
            | u32::from(rc)
    }

    fn a(op: u32, d: u32, a: u32, b: u32, c: u32, xo: u32, rc: bool) -> u32 {
        (op << 26)
            | ((d & 31) << 21)
            | ((a & 31) << 16)
            | ((b & 31) << 11)
            | ((c & 31) << 6)
            | ((xo & 0x1F) << 1)
            | u32::from(rc)
    }

    fn encode_spr(spr_id: u16) -> u32 {
        let lo = u32::from(spr_id & 0x1F);
        let hi = u32::from((spr_id >> 5) & 0x1F);
        (lo << 5) | hi
    }

    // --- Integer ALU & immediate ---
    pub fn nop(&mut self) {
        self.ori(0, 0, 0);
    }

    pub fn addi(&mut self, rd: u32, ra: u32, simm: i16) {
        self.emit(Self::d(14, rd, ra, simm));
    }

    pub fn addis(&mut self, rd: u32, ra: u32, simm: i16) {
        self.emit(Self::d(15, rd, ra, simm));
    }

    pub fn li(&mut self, rd: u32, simm: i16) {
        self.addi(rd, 0, simm);
    }

    pub fn lis(&mut self, rd: u32, simm: i16) {
        self.addis(rd, 0, simm);
    }

    pub fn ori(&mut self, ra: u32, rs: u32, uimm: u16) {
        self.emit(Self::du(24, rs, ra, uimm));
    }

    pub fn oris(&mut self, ra: u32, rs: u32, uimm: u16) {
        self.emit(Self::du(25, rs, ra, uimm));
    }

    pub fn andi_rc(&mut self, ra: u32, rs: u32, uimm: u16) {
        self.emit(Self::du(28, rs, ra, uimm));
    }

    /// Loads an arbitrary 32-bit constant into `rd` using `lis` + `ori`.
    pub fn load_u32(&mut self, rd: u32, value: u32) {
        self.lis(rd, (value >> 16) as i16);
        self.ori(rd, rd, value as u16);
    }

    pub fn add(&mut self, rd: u32, ra: u32, rb: u32) {
        self.emit(Self::x(31, rd, ra, rb, 266, false));
    }

    pub fn subf(&mut self, rd: u32, ra: u32, rb: u32) {
        self.emit(Self::x(31, rd, ra, rb, 40, false));
    }

    pub fn mullw(&mut self, rd: u32, ra: u32, rb: u32) {
        self.emit(Self::x(31, rd, ra, rb, 235, false));
    }

    pub fn or(&mut self, ra: u32, rs: u32, rb: u32) {
        self.emit(Self::x(31, rs, ra, rb, 444, false));
    }

    pub fn mr(&mut self, ra: u32, rs: u32) {
        self.or(ra, rs, rs);
    }

    pub fn rlwinm(&mut self, ra: u32, rs: u32, sh: u32, mb: u32, me: u32, rc: bool) {
        let word = (21 << 26)
            | ((rs & 31) << 21)
            | ((ra & 31) << 16)
            | ((sh & 31) << 11)
            | ((mb & 31) << 6)
            | ((me & 31) << 1)
            | u32::from(rc);
        self.emit(word);
    }

    pub fn rlwimi(&mut self, ra: u32, rs: u32, sh: u32, mb: u32, me: u32, rc: bool) {
        let word = (20 << 26)
            | ((rs & 31) << 21)
            | ((ra & 31) << 16)
            | ((sh & 31) << 11)
            | ((mb & 31) << 6)
            | ((me & 31) << 1)
            | u32::from(rc);
        self.emit(word);
    }

    pub fn cmpwi(&mut self, crf: u32, ra: u32, simm: i16) {
        self.emit(Self::d(11, (crf & 7) << 2, ra, simm));
    }

    pub fn cmplwi(&mut self, crf: u32, ra: u32, uimm: u16) {
        self.emit(Self::du(10, (crf & 7) << 2, ra, uimm));
    }

    pub fn cmpw(&mut self, crf: u32, ra: u32, rb: u32) {
        self.emit(Self::x(31, (crf & 7) << 2, ra, rb, 0, false));
    }

    // --- Integer load / store / atomic / cache ---
    pub fn lbz(&mut self, rd: u32, ra: u32, d: i16) {
        self.emit(Self::d(34, rd, ra, d));
    }

    pub fn stb(&mut self, rs: u32, ra: u32, d: i16) {
        self.emit(Self::d(38, rs, ra, d));
    }

    pub fn lhz(&mut self, rd: u32, ra: u32, d: i16) {
        self.emit(Self::d(40, rd, ra, d));
    }

    pub fn sth(&mut self, rs: u32, ra: u32, d: i16) {
        self.emit(Self::d(44, rs, ra, d));
    }

    pub fn lwz(&mut self, rd: u32, ra: u32, d: i16) {
        self.emit(Self::d(32, rd, ra, d));
    }

    pub fn lwzu(&mut self, rd: u32, ra: u32, d: i16) {
        self.emit(Self::d(33, rd, ra, d));
    }

    pub fn stw(&mut self, rs: u32, ra: u32, d: i16) {
        self.emit(Self::d(36, rs, ra, d));
    }

    pub fn stwu(&mut self, rs: u32, ra: u32, d: i16) {
        self.emit(Self::d(37, rs, ra, d));
    }

    pub fn lwbrx(&mut self, rd: u32, ra: u32, rb: u32) {
        self.emit(Self::x(31, rd, ra, rb, 534, false));
    }

    pub fn sthbrx(&mut self, rs: u32, ra: u32, rb: u32) {
        self.emit(Self::x(31, rs, ra, rb, 918, false));
    }

    pub fn lmw(&mut self, rd: u32, ra: u32, d: i16) {
        self.emit(Self::d(46, rd, ra, d));
    }

    pub fn stmw(&mut self, rs: u32, ra: u32, d: i16) {
        self.emit(Self::d(47, rs, ra, d));
    }

    pub fn lwarx(&mut self, rd: u32, ra: u32, rb: u32) {
        self.emit(Self::x(31, rd, ra, rb, 20, false));
    }

    pub fn stwcx_rc(&mut self, rs: u32, ra: u32, rb: u32) {
        self.emit(Self::x(31, rs, ra, rb, 150, true));
    }

    pub fn dcbz(&mut self, ra: u32, rb: u32) {
        self.emit(Self::x(31, 0, ra, rb, 1014, false));
    }

    // --- Branches ---
    fn encode_b(from_pc: u32, target_pc: u32, lk: bool) -> u32 {
        let rel = target_pc.wrapping_sub(from_pc) as i32;
        assert!(rel % 4 == 0, "unaligned branch target");
        (18 << 26) | ((rel as u32) & 0x03FF_FFFC) | u32::from(lk)
    }

    fn encode_bc(from_pc: u32, bo: u32, bi: u32, target_pc: u32, lk: bool) -> u32 {
        let rel = target_pc.wrapping_sub(from_pc) as i32;
        assert!(rel % 4 == 0, "unaligned conditional branch target");
        assert!(
            (-32768..=32764).contains(&rel),
            "bc displacement out of range"
        );
        (16 << 26) | ((bo & 31) << 21) | ((bi & 31) << 16) | ((rel as u32) & 0xFFFC) | u32::from(lk)
    }

    pub fn b_to(&mut self, target_pc: u32) {
        let from = self.pc();
        self.emit(Self::encode_b(from, target_pc, false));
    }

    pub fn bl_to(&mut self, target_pc: u32) {
        let from = self.pc();
        self.emit(Self::encode_b(from, target_pc, true));
    }

    pub fn patch_b(&mut self, slot: usize, target_pc: u32) {
        let from = self.origin.wrapping_add((slot as u32) * 4);
        self.words[slot] = Self::encode_b(from, target_pc, false);
    }

    pub fn patch_bl(&mut self, slot: usize, target_pc: u32) {
        let from = self.origin.wrapping_add((slot as u32) * 4);
        self.words[slot] = Self::encode_b(from, target_pc, true);
    }

    pub fn bc_to(&mut self, bo: u32, bi: u32, target_pc: u32) {
        let from = self.pc();
        self.emit(Self::encode_bc(from, bo, bi, target_pc, false));
    }

    pub fn patch_bc(&mut self, slot: usize, bo: u32, bi: u32, target_pc: u32) {
        let from = self.origin.wrapping_add((slot as u32) * 4);
        self.words[slot] = Self::encode_bc(from, bo, bi, target_pc, false);
    }

    /// `beq cr0, target_pc`
    pub fn beq_to(&mut self, target_pc: u32) {
        self.bc_to(12, 2, target_pc);
    }

    /// `bne cr0, target_pc`
    pub fn bne_to(&mut self, target_pc: u32) {
        self.bc_to(4, 2, target_pc);
    }

    /// `bdnz target_pc`
    pub fn bdnz_to(&mut self, target_pc: u32) {
        self.bc_to(16, 0, target_pc);
    }

    pub fn blr(&mut self) {
        self.emit((19 << 26) | (20 << 21) | (16 << 1));
    }

    // --- System / SPR / MMU ---
    pub fn sc(&mut self) {
        self.emit((17 << 26) | 2);
    }

    pub fn rfi(&mut self) {
        self.emit((19 << 26) | (50 << 1));
    }

    pub fn sync(&mut self) {
        self.emit(Self::x(31, 0, 0, 0, 598, false));
    }

    pub fn isync(&mut self) {
        self.emit((19 << 26) | (150 << 1));
    }

    pub fn mfmsr(&mut self, rd: u32) {
        self.emit(Self::x(31, rd, 0, 0, 83, false));
    }

    pub fn mtmsr(&mut self, rs: u32) {
        self.emit(Self::x(31, rs, 0, 0, 146, false));
    }

    pub fn mfspr(&mut self, rd: u32, spr_id: u16) {
        let enc = Self::encode_spr(spr_id);
        self.emit((31 << 26) | ((rd & 31) << 21) | (enc << 11) | (339 << 1));
    }

    pub fn mtspr(&mut self, spr_id: u16, rs: u32) {
        let enc = Self::encode_spr(spr_id);
        self.emit((31 << 26) | ((rs & 31) << 21) | (enc << 11) | (467 << 1));
    }

    pub fn mftb(&mut self, rd: u32, tbr_id: u16) {
        let enc = Self::encode_spr(tbr_id);
        self.emit((31 << 26) | ((rd & 31) << 21) | (enc << 11) | (371 << 1));
    }

    pub fn mtsr(&mut self, sr: u32, rs: u32) {
        self.emit((31 << 26) | ((rs & 31) << 21) | ((sr & 15) << 16) | (210 << 1));
    }

    pub fn mflr(&mut self, rd: u32) {
        self.mfspr(rd, spr::id::LR);
    }

    pub fn mtlr(&mut self, rs: u32) {
        self.mtspr(spr::id::LR, rs);
    }

    pub fn mtctr(&mut self, rs: u32) {
        self.mtspr(spr::id::CTR, rs);
    }

    // --- Floating-point ---
    pub fn lfs(&mut self, frd: u32, ra: u32, d: i16) {
        self.emit(Self::d(48, frd, ra, d));
    }

    pub fn lfd(&mut self, frd: u32, ra: u32, d: i16) {
        self.emit(Self::d(50, frd, ra, d));
    }

    pub fn stfs(&mut self, frs: u32, ra: u32, d: i16) {
        self.emit(Self::d(52, frs, ra, d));
    }

    pub fn stfd(&mut self, frs: u32, ra: u32, d: i16) {
        self.emit(Self::d(54, frs, ra, d));
    }

    pub fn stfiwx(&mut self, frs: u32, ra: u32, rb: u32) {
        self.emit(Self::x(31, frs, ra, rb, 983, false));
    }

    pub fn fmadd(&mut self, frd: u32, fra: u32, frc: u32, frb: u32, rc: bool) {
        self.emit(Self::a(63, frd, fra, frb, frc, 29, rc));
    }

    pub fn fdivs(&mut self, frd: u32, fra: u32, frb: u32, rc: bool) {
        self.emit(Self::a(59, frd, fra, frb, 0, 18, rc));
    }

    pub fn fctiwz(&mut self, frd: u32, frb: u32, rc: bool) {
        self.emit(Self::x(63, frd, 0, frb, 15, rc));
    }

    pub fn fcmpu(&mut self, crf: u32, fra: u32, frb: u32) {
        self.emit(Self::x(63, (crf & 7) << 2, fra, frb, 0, false));
    }
}
