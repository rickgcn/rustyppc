//! Differential verification suite asserting bit-exact parity between [`Ppc32Cpu`] (reference
//! interpreter) and [`Ppc32Jit`] across integer ALU, rotates/shifts, branches, scalar & FPU
//! loads/stores, BAT/HTAB MMU faults, self-modifying code, and randomized instruction streams.

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::{BusFault, BusResult, MemoryBus};
use rustyppc_core::irq::{CpuId, InterruptController, IrqId};
use rustyppc_core::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable};
use rustyppc_cpu::cpu::StepStatus;
use rustyppc_cpu::ppc::Ppc32Cpu;
use rustyppc_cpu::ppc::exception::msr;
use rustyppc_cpu::ppc::mpc750;
use rustyppc_jit::context::{GuestMemoryView, JitBus};
use rustyppc_jit::engine::Ppc32Jit;

struct NoIrq;

impl Snapshotable for NoIrq {
    fn snapshot_id(&self) -> &'static str {
        "test.no_irq"
    }
    fn save_state(&self, _writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        Ok(())
    }
    fn load_state(
        &mut self,
        _version: u32,
        _reader: &mut dyn SnapshotReader,
    ) -> SnapshotResult<()> {
        Ok(())
    }
}

impl InterruptController for NoIrq {
    fn is_pending_for(&self, _cpu: CpuId) -> bool {
        false
    }
    fn acknowledge(&mut self, _cpu: CpuId) -> Option<IrqId> {
        None
    }
    fn reset(&mut self, _hard: bool) {}
}

struct TestBus {
    ram: Vec<u8>,
    mmio_reads: u32,
    mmio_writes: u32,
    mmio_last_val: u32,
    mmio_touched: bool,
    tb_clock: Option<(u64, u64)>,
}

impl TestBus {
    fn new(ram_size: usize) -> Self {
        Self {
            ram: vec![0u8; ram_size],
            mmio_reads: 0,
            mmio_writes: 0,
            mmio_last_val: 0xDEAD_BEEF,
            mmio_touched: false,
            tb_clock: None,
        }
    }

    fn write_program(&mut self, base_pa: u32, words: &[u32]) {
        for (i, &w) in words.iter().enumerate() {
            let off = base_pa as usize + i * 4;
            self.ram[off..off + 4].copy_from_slice(&w.to_be_bytes());
        }
    }
}

impl MemoryBus for TestBus {
    fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8> {
        let pa = addr.as_u32();
        if (pa as usize) < self.ram.len() {
            Ok(self.ram[pa as usize])
        } else if (0xF000_0000..0xF000_1000).contains(&pa) {
            self.mmio_reads += 1;
            self.mmio_touched = true;
            Ok((self.mmio_last_val >> ((3 - (pa & 3)) * 8)) as u8)
        } else {
            Err(BusFault::Unmapped)
        }
    }

    fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16> {
        let pa = addr.as_u32() as usize;
        if pa + 2 <= self.ram.len() {
            Ok(u16::from_be_bytes([self.ram[pa], self.ram[pa + 1]]))
        } else if (0xF000_0000..0xF000_1000).contains(&addr.as_u32()) {
            self.mmio_reads += 1;
            self.mmio_touched = true;
            Ok(self.mmio_last_val as u16)
        } else {
            Err(BusFault::Unmapped)
        }
    }

    fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
        let pa = addr.as_u32() as usize;
        if pa + 4 <= self.ram.len() {
            Ok(u32::from_be_bytes([
                self.ram[pa],
                self.ram[pa + 1],
                self.ram[pa + 2],
                self.ram[pa + 3],
            ]))
        } else if (0xF000_0000..0xF000_1000).contains(&addr.as_u32()) {
            self.mmio_reads += 1;
            self.mmio_touched = true;
            Ok(self.mmio_last_val)
        } else {
            Err(BusFault::Unmapped)
        }
    }

    fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64> {
        let pa = addr.as_u32() as usize;
        if pa + 8 <= self.ram.len() {
            Ok(u64::from_be_bytes(self.ram[pa..pa + 8].try_into().unwrap()))
        } else {
            Err(BusFault::Unmapped)
        }
    }

    fn write_u8(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
        let pa = addr.as_u32() as usize;
        if pa < self.ram.len() {
            self.ram[pa] = val;
            Ok(())
        } else if (0xF000_0000..0xF000_1000).contains(&addr.as_u32()) {
            self.mmio_writes += 1;
            self.mmio_last_val = u32::from(val);
            self.mmio_touched = true;
            Ok(())
        } else {
            Err(BusFault::Unmapped)
        }
    }

    fn write_u16(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
        let pa = addr.as_u32() as usize;
        if pa + 2 <= self.ram.len() {
            self.ram[pa..pa + 2].copy_from_slice(&val.to_be_bytes());
            Ok(())
        } else if (0xF000_0000..0xF000_1000).contains(&addr.as_u32()) {
            self.mmio_writes += 1;
            self.mmio_last_val = u32::from(val);
            self.mmio_touched = true;
            Ok(())
        } else {
            Err(BusFault::Unmapped)
        }
    }

    fn write_u32(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
        let pa = addr.as_u32() as usize;
        if pa + 4 <= self.ram.len() {
            self.ram[pa..pa + 4].copy_from_slice(&val.to_be_bytes());
            Ok(())
        } else if (0xF000_0000..0xF000_1000).contains(&addr.as_u32()) {
            self.mmio_writes += 1;
            self.mmio_last_val = val;
            self.mmio_touched = true;
            Ok(())
        } else {
            Err(BusFault::Unmapped)
        }
    }

    fn write_u64(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
        let pa = addr.as_u32() as usize;
        if pa + 8 <= self.ram.len() {
            self.ram[pa..pa + 8].copy_from_slice(&val.to_be_bytes());
            Ok(())
        } else {
            Err(BusFault::Unmapped)
        }
    }
}

impl JitBus for TestBus {
    fn jit_mmio_touched(&self) -> bool {
        self.mmio_touched
    }

    fn jit_timebase_clock(&self) -> Option<(u64, u64)> {
        self.tb_clock
    }
}

// --- Mini PowerPC32 assemblers ---
const fn enc_spr(spr: u32) -> u32 {
    ((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F)
}
const fn d_form(op: u32, rd: u32, ra: u32, imm: i16) -> u32 {
    (op << 26) | (rd << 21) | (ra << 16) | (imm as u16 as u32)
}
const fn d_uform(op: u32, rd: u32, ra: u32, imm: u16) -> u32 {
    (op << 26) | (rd << 21) | (ra << 16) | (imm as u32)
}
const fn x_form(op: u32, a: u32, b: u32, c: u32, xo: u32, rc: bool) -> u32 {
    (op << 26) | (a << 21) | (b << 16) | (c << 11) | (xo << 1) | (rc as u32)
}
const fn xo_form(rd: u32, ra: u32, rb: u32, oe: bool, xo9: u32, rc: bool) -> u32 {
    (31 << 26)
        | (rd << 21)
        | (ra << 16)
        | (rb << 11)
        | ((oe as u32) << 10)
        | (xo9 << 1)
        | (rc as u32)
}
const fn m_form(op: u32, rs: u32, ra: u32, sh_rb: u32, mb: u32, me: u32, rc: bool) -> u32 {
    (op << 26) | (rs << 21) | (ra << 16) | (sh_rb << 11) | (mb << 6) | (me << 1) | (rc as u32)
}
const fn b_form(disp: i32, aa: bool, lk: bool) -> u32 {
    (18 << 26) | ((disp as u32) & 0x03FF_FFFC) | ((aa as u32) << 1) | (lk as u32)
}
const fn bc_form(bo: u32, bi: u32, disp: i16, aa: bool, lk: bool) -> u32 {
    (16 << 26)
        | (bo << 21)
        | (bi << 16)
        | ((disp as u16 as u32) & 0xFFFC)
        | ((aa as u32) << 1)
        | (lk as u32)
}

/// Runs `steps` architectural steps on both Interpreter and JIT and asserts bit-exact parity.
fn run_differential<F>(ram_size: usize, setup: F, steps: u32) -> (Ppc32Cpu, Ppc32Jit)
where
    F: Fn(&mut Ppc32Cpu, &mut TestBus),
{
    let mut cpu_interp = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
    let mut cpu_jit = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
    let mut bus_interp = TestBus::new(ram_size);
    let mut bus_jit = TestBus::new(ram_size);

    setup(&mut cpu_interp, &mut bus_interp);
    setup(&mut cpu_jit, &mut bus_jit);

    let mut jit = Ppc32Jit::with_compile_threshold(ram_size, 1).expect("JIT init failed");

    for _ in 0..steps {
        let st = cpu_interp.step(&mut bus_interp, &NoIrq);
        assert!(matches!(st, StepStatus::Retired { .. }));
    }

    let mut remaining = steps;
    while remaining > 0 {
        bus_jit.mmio_touched = false;
        let ram_ptr = bus_jit.ram.as_mut_ptr();
        let ram_len = bus_jit.ram.len() as u64;
        // SAFETY: `bus_jit.ram` is exclusively owned in this test loop.
        let out = unsafe {
            jit.step_block_raw(
                &mut cpu_jit,
                &mut bus_jit,
                &NoIrq,
                remaining,
                ram_ptr,
                ram_len,
                core::ptr::null(),
                0,
                0,
            )
        };
        assert!(
            matches!(out.last_status, StepStatus::Retired { .. }),
            "unexpected JIT status: {:?}",
            out.last_status
        );
        assert!(out.steps_retired > 0 && out.steps_retired <= remaining);
        remaining -= out.steps_retired;
    }

    let s1 = cpu_interp.state();
    let s2 = cpu_jit.state();
    assert_eq!(s1.pc, s2.pc, "PC mismatch");
    assert_eq!(s1.gpr, s2.gpr, "GPR mismatch");
    assert_eq!(s1.fpr, s2.fpr, "FPR mismatch");
    assert_eq!(s1.cr, s2.cr, "CR mismatch");
    assert_eq!(s1.xer, s2.xer, "XER mismatch");
    assert_eq!(s1.lr, s2.lr, "LR mismatch");
    assert_eq!(s1.ctr, s2.ctr, "CTR mismatch");
    assert_eq!(s1.msr, s2.msr, "MSR mismatch");
    assert_eq!(s1.fpscr, s2.fpscr, "FPSCR mismatch");
    assert_eq!(s1.cycles, s2.cycles, "cycles mismatch");
    assert_eq!(s1.srr0, s2.srr0, "SRR0 mismatch");
    assert_eq!(s1.srr1, s2.srr1, "SRR1 mismatch");
    assert_eq!(s1.dar, s2.dar, "DAR mismatch");
    assert_eq!(s1.dsisr, s2.dsisr, "DSISR mismatch");
    assert_eq!(bus_interp.ram, bus_jit.ram, "RAM mismatch");
    assert_eq!(
        bus_interp.mmio_reads, bus_jit.mmio_reads,
        "MMIO reads mismatch"
    );
    assert_eq!(
        bus_interp.mmio_writes, bus_jit.mmio_writes,
        "MMIO writes mismatch"
    );

    (cpu_jit, jit)
}

#[test]
fn diff_integer_alu_rotates_shifts_divides_and_branches() {
    let prog = [
        // Seed registers with edge values
        d_form(15, 3, 0, -32768),  // lis r3, 0x8000 (i32::MIN)
        d_form(14, 4, 0, -1),      // li r4, -1
        d_form(14, 5, 0, 0),       // li r5, 0
        d_form(14, 6, 0, 7),       // li r6, 7
        d_form(15, 7, 0, 0x1234),  // lis r7, 0x1234
        d_uform(24, 7, 7, 0x5678), // ori r7, r7, 0x5678
        // divw / divwu edge cases (must not trap, must set OV+SO)
        xo_form(8, 3, 4, true, 491, true), // divwo. r8, r3, r4 (MIN / -1 -> 0, OV=1)
        xo_form(9, 7, 5, true, 459, true), // divwuo. r9, r7, r5 (div by 0 -> 0, OV=1)
        xo_form(10, 7, 6, true, 491, true), // divwo. r10, r7, r6
        xo_form(11, 7, 6, false, 459, false), // divwu r11, r7, r6
        // Multiply + high word
        d_form(7, 12, 7, -123),             // mulli r12, r7, -123
        xo_form(13, 3, 7, true, 235, true), // mullwo. r13, r3, r7
        x_form(31, 14, 3, 7, 75, true),     // mulhw. r14, r3, r7
        x_form(31, 15, 3, 7, 11, true),     // mulhwu. r15, r3, r7
        // Carry chains (addc, adde, subfc, subfe, addme, addze, subfme, subfze, neg)
        xo_form(16, 4, 6, true, 10, true), // addco. r16, r4, r6 (sets CA)
        xo_form(17, 7, 6, false, 138, true), // adde. r17, r7, r6
        xo_form(18, 6, 7, true, 8, false), // subfco r18, r6, r7
        xo_form(19, 7, 6, false, 136, true), // subfe. r19, r7, r6
        xo_form(20, 3, 0, true, 104, true), // nego. r20, r3 (overflow!)
        xo_form(21, 5, 0, false, 234, false), // addme r21, r5
        xo_form(22, 5, 0, false, 202, false), // addze r22, r5
        xo_form(23, 6, 0, false, 232, false), // subfme r23, r6
        xo_form(24, 6, 0, false, 200, false), // subfze r24, r6
        // Rotates & shifts (wrapped mask, sh=0, sh=35, sraw/srawi negative)
        m_form(21, 7, 25, 12, 24, 7, true), // rlwinm. r25, r7, 12, 24, 7 (wrap!)
        m_form(20, 7, 25, 4, 8, 23, true),  // rlwimi. r25, r7, 4, 8, 23
        d_form(14, 26, 0, 35),              // li r26, 35 (sh >= 32)
        x_form(31, 7, 27, 26, 24, true),    // slw. r27, r7, r26 (-> 0)
        x_form(31, 7, 28, 26, 536, true),   // srw. r28, r7, r26 (-> 0)
        x_form(31, 3, 29, 26, 792, true),   // sraw. r29, r3, r26 (-> -1, CA=1)
        x_form(31, 3, 30, 5, 824, true),    // srawi. r30, r3, 5
        x_form(31, 3, 31, 0, 824, true),    // srawi. r31, r3, 0 (CA=0)
        // Loop via CTR + bdnz
        d_form(14, 1, 0, 10), // li r1, 10
        x_form(31, 1, enc_spr(9) >> 5, enc_spr(9) & 0x1F, 467, false), // mtctr r1
        d_form(14, 2, 0, 0),  // li r2, 0
        // Loop body (+0x88):
        d_form(14, 2, 2, 3),              // addi r2, r2, 3
        bc_form(16, 0, -4, false, false), // bdnz -4
        b_form(0, false, false),          // b .
    ];

    let (cpu, jit) = run_differential(
        0x10000,
        |cpu, bus| {
            bus.write_program(0x1000, &prog);
            cpu.state_mut().pc = 0x1000;
            cpu.state_mut().msr = 0;
        },
        120,
    );
    assert_eq!(cpu.state().gpr[2], 30);
    assert!(jit.compile_count() >= 1);
}

#[test]
fn diff_loads_stores_mmu_unaligned_fpu_and_mmio() {
    // Set up DBAT0/IBAT0 mapping EA 0x8000_0000 -> PA 0x0000_0000 (128 KiB, RW)
    // and DBAT1 mapping EA 0xF000_0000 -> PA 0xF000_0000 (128 KiB, RW, CI) for MMIO.
    let prog = [
        d_form(15, 3, 0, -32768),  // lis r3, 0x8000 (data base = 0x8000_4000)
        d_uform(24, 3, 3, 0x4000), // ori r3, r3, 0x4000
        d_form(15, 4, 0, 0x1122),  // lis r4, 0x1122
        d_uform(24, 4, 4, 0x3344), // ori r4, r4, 0x3344
        // Aligned + update stores & loads
        d_form(37, 4, 3, 4), // stwu r4, 4(r3) -> [0x4004]=0x11223344, r3=0x80004004
        d_form(32, 5, 3, 0), // lwz r5, 0(r3)
        d_form(42, 6, 3, 2), // lha r6, 2(r3) (0x3344)
        d_form(34, 7, 3, 1), // lbz r7, 1(r3) (0x22)
        // Byte-reversed indexed store & load
        d_form(14, 8, 0, 8),             // li r8, 8
        x_form(31, 4, 3, 8, 662, false), // stwbrx r4, r3, r8
        x_form(31, 9, 3, 8, 534, false), // lwbrx r9, r3, r8
        // Unaligned 32-bit store & load (offset +1)
        d_form(36, 4, 3, 13),  // stw r4, 13(r3)
        d_form(32, 10, 3, 13), // lwz r10, 13(r3)
        // FPU double store/load + bit moves (fneg/fabs/fnabs/fmr)
        d_form(54, 1, 3, 28),            // stfd f1, 28(r3) (0x4020, 8B aligned!)
        d_form(50, 2, 3, 28),            // lfd f2, 28(r3)
        x_form(63, 3, 0, 2, 40, false),  // fneg f3, f2
        x_form(63, 4, 0, 3, 264, false), // fabs f4, f3
        x_form(63, 5, 0, 4, 136, false), // fnabs f5, f4
        // MMIO write & read via DBAT1 (0xF000_0000)
        d_form(15, 11, 0, -4096), // lis r11, 0xF000
        d_form(36, 4, 11, 0),     // stw r4, 0(r11) -> MMIO write!
        d_form(32, 12, 11, 0),    // lwz r12, 0(r11) -> MMIO read!
        b_form(0, false, false),  // b .
    ];

    let (cpu, _) = run_differential(
        0x10000,
        |cpu, bus| {
            bus.write_program(0x1000, &prog);
            let st = cpu.state_mut();
            st.pc = 0x8000_1000;
            st.msr = msr::IR | msr::DR | msr::FP;
            st.fpr[1] = 0x4009_21FB_5444_2D18; // pi
            // IBAT0/DBAT0: EA 0x8000_0000, BL=0 (128 KiB), Vs=1, Vp=1 -> PA 0, PP=2 (RW)
            st.ibat[0].upper = 0x8000_0003;
            st.ibat[0].lower = 0x0000_0002;
            st.dbat[0].upper = 0x8000_0003;
            st.dbat[0].lower = 0x0000_0002;
            // DBAT1: EA 0xF000_0000 -> PA 0xF000_0000, WIMG=0101 (CI+G), PP=2
            st.dbat[1].upper = 0xF000_0003;
            st.dbat[1].lower = 0xF000_002A;
        },
        40,
    );
    assert_eq!(cpu.state().gpr[5], 0x1122_3344);
    assert_eq!(cpu.state().gpr[9], 0x1122_3344);
    assert_eq!(cpu.state().gpr[10], 0x1122_3344);
    assert_eq!(cpu.state().gpr[12], 0x1122_3344);
    assert_eq!(cpu.state().fpr[2], 0x4009_21FB_5444_2D18);
    assert_eq!(cpu.state().fpr[3], 0xC009_21FB_5444_2D18);
    assert_eq!(cpu.state().fpr[4], 0x4009_21FB_5444_2D18);
    assert_eq!(cpu.state().fpr[5], 0xC009_21FB_5444_2D18);
}

#[test]
fn diff_intra_block_and_cross_block_self_modifying_code() {
    // Tests both:
    // 1. Intra-block SMC: `stw` overwrites an instruction 2 words ahead in the SAME block!
    // 2. Cross-block SMC + `icbi`: overwrites an instruction on a compiled hot page and re-calls it!
    let new_addi_r5_99 = d_form(14, 5, 0, 99);
    let new_addi_r6_77 = d_form(14, 6, 0, 77);
    let prog = [
        // 0x1000: load `li r5, 99` into r4
        d_form(15, 4, 0, (new_addi_r5_99 >> 16) as i16),
        d_uform(24, 4, 4, new_addi_r5_99 as u16),
        d_form(14, 3, 0, 0x1014), // li r3, 0x1014 (target insn inside THIS block!)
        d_form(36, 4, 3, 0),      // stw r4, 0(r3) -> intra-block SMC!
        d_form(14, 5, 0, 1),      // 0x1010: li r5, 1
        d_form(14, 5, 0, 2),      // 0x1014: overwritten to `li r5, 99`!
        // Call subroutine at 0x2000 (initially `li r6, 11; blr`)
        b_form(0x0FE8, false, true), // 0x1018: bl 0x2000
        // Overwrite 0x2000 with `li r6, 77` + `icbi` and call again
        d_form(15, 7, 0, (new_addi_r6_77 >> 16) as i16),
        d_uform(24, 7, 7, new_addi_r6_77 as u16),
        d_form(14, 8, 0, 0x2000),        // li r8, 0x2000
        d_form(36, 7, 8, 0),             // stw r7, 0(r8) -> invalidates page 2!
        x_form(31, 0, 0, 8, 982, false), // icbi r0, r8
        b_form(0x0FD0, false, true),     // 0x1030: bl 0x2000 (must execute `li r6, 77`!)
        b_form(0, false, false),         // b .
    ];
    let sub = [
        d_form(14, 6, 0, 11),            // 0x2000: li r6, 11
        x_form(19, 20, 0, 0, 16, false), // 0x2004: blr
    ];

    let (cpu, jit) = run_differential(
        0x10000,
        |cpu, bus| {
            bus.write_program(0x1000, &prog);
            bus.write_program(0x2000, &sub);
            cpu.state_mut().pc = 0x1000;
            cpu.state_mut().msr = 0;
        },
        30,
    );
    assert_eq!(cpu.state().gpr[5], 99);
    assert_eq!(cpu.state().gpr[6], 77);
    assert!(jit.invalidation_count() >= 2);
}

#[test]
fn diff_faulting_update_load_and_fpu_alignment_exception() {
    // 1. Faulting `lwzu r5, 4(r3)` on unmapped address must NOT clobber r3 or r5 and must vector
    //    to 0x300 (DSI), which clears MSR[FP].
    // 2. Inside DSI handler (0x300), re-enable MSR[FP] via `mtmsr` and execute misaligned
    //    `lfd f1, 1(r6)` -> must vector to 0x600 (Alignment).
    let prog = [
        d_form(15, 3, 0, 0x5000), // lis r3, 0x5000 (unmapped!)
        d_form(14, 5, 0, 42),     // li r5, 42
        d_form(33, 5, 3, 4),      // lwzu r5, 4(r3) -> DSI at 0x1008!
        b_form(0, false, false),
    ];
    let dsi_handler = [
        d_form(14, 7, 0, msr::FP as i16), // li r7, MSR[FP]
        x_form(31, 7, 0, 0, 146, false),  // mtmsr r7 (re-enable FP in real mode)
        d_form(14, 6, 0, 0x4000),         // li r6, 0x4000
        d_form(50, 1, 6, 1),              // lfd f1, 1(r6) -> Alignment at 0x30C!
        b_form(0, false, false),
    ];
    let align_handler = [
        d_form(14, 20, 0, 123), // li r20, 123
        b_form(0, false, false),
    ];

    let (cpu, _) = run_differential(
        0x10000,
        |cpu, bus| {
            bus.write_program(0x1000, &prog);
            bus.write_program(0x0300, &dsi_handler);
            bus.write_program(0x0600, &align_handler);
            let st = cpu.state_mut();
            st.pc = 0x1000;
            st.msr = msr::IR | msr::DR | msr::FP;
            // Map 0x0000_0000..0x0002_0000 (128 KiB) via BAT0; 0x5000_0000 stays unmapped!
            st.ibat[0].upper = 0x0000_0003;
            st.ibat[0].lower = 0x0000_0002;
            st.dbat[0].upper = 0x0000_0003;
            st.dbat[0].lower = 0x0000_0002;
        },
        20,
    );
    assert_eq!(cpu.state().gpr[3], 0x5000_0000); // r3 NOT updated on DSI!
    assert_eq!(cpu.state().gpr[5], 42); // r5 NOT clobbered!
    assert_eq!(cpu.state().gpr[20], 123);
    assert_eq!(cpu.state().srr0, 0x030C);
    assert_eq!(cpu.state().dar, 0x4001);
}

#[test]
fn diff_randomized_instruction_streams() {
    // Deterministic xorshift64 fuzzing of 64 random multi-block instruction streams.
    let mut seed = 0x9E37_79B9_7F4A_7C15u64;
    let mut next_u32 = || -> u32 {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 16) as u32
    };

    for trial in 0..64 {
        let mut prog = Vec::with_capacity(48);
        for _ in 0..44 {
            let rd = (next_u32() % 8) + 1; // r1..=r8
            let ra = (next_u32() % 8) + 1;
            let rb = (next_u32() % 8) + 1;
            let rc = (next_u32() & 1) != 0;
            let oe = (next_u32() & 1) != 0;
            let imm = next_u32() as i16;
            let uimm = next_u32() as u16;
            let insn = match next_u32() % 22 {
                0 => d_form(14, rd, ra, imm),
                1 => d_form(15, rd, ra, imm),
                2 => d_form(12, rd, ra, imm),
                3 => d_form(13, rd, ra, imm),
                4 => d_form(8, rd, ra, imm),
                5 => d_form(7, rd, ra, imm),
                6 => d_form(11, next_u32() % 8, ra, imm),
                7 => d_uform(10, next_u32() % 8, ra, uimm),
                8 => d_uform(24 + (next_u32() % 6), ra, rd, uimm),
                9 => m_form(
                    21,
                    rd,
                    ra,
                    next_u32() % 32,
                    next_u32() % 32,
                    next_u32() % 32,
                    rc,
                ),
                10 => m_form(
                    20,
                    rd,
                    ra,
                    next_u32() % 32,
                    next_u32() % 32,
                    next_u32() % 32,
                    rc,
                ),
                11 => m_form(23, rd, ra, rb, next_u32() % 32, next_u32() % 32, rc),
                12 => {
                    let xos = [
                        8, 10, 40, 104, 136, 138, 200, 202, 232, 234, 235, 266, 459, 491,
                    ];
                    xo_form(rd, ra, rb, oe, xos[(next_u32() as usize) % xos.len()], rc)
                }
                13 => {
                    let xos = [
                        11, 24, 26, 28, 60, 75, 124, 284, 316, 412, 444, 476, 536, 792, 922, 954,
                    ];
                    x_form(31, rd, ra, rb, xos[(next_u32() as usize) % xos.len()], rc)
                }
                14 => x_form(31, rd, ra, next_u32() % 32, 824, rc), // srawi
                15 => x_form(31, next_u32() % 8, ra, rb, if rc { 0 } else { 32 }, false), // cmp/cmpl
                16 => {
                    // Store to scratch RAM 0x4000..0x40FC via r10
                    let off = ((next_u32() % 60) * 4) as i16;
                    d_form(36, rd, 10, off)
                }
                17 => {
                    // Load from scratch RAM 0x4000..0x40FC via r10
                    let off = ((next_u32() % 60) * 4) as i16;
                    d_form(32, rd, 10, off)
                }
                18 => {
                    // Unaligned halfword/word load from scratch RAM
                    let off = (next_u32() % 200) as i16;
                    d_form(42, rd, 10, off) // lha
                }
                19 => {
                    // Conditional forward skip (+8 bytes)
                    bc_form(if rc { 12 } else { 4 }, next_u32() % 32, 8, false, false)
                }
                20 => {
                    // CR logical op
                    let xos = [33, 129, 193, 225, 257, 289, 417, 449];
                    x_form(
                        19,
                        next_u32() % 32,
                        next_u32() % 32,
                        next_u32() % 32,
                        xos[(next_u32() as usize) % xos.len()],
                        false,
                    )
                }
                _ => x_form(31, rd, 0, 0, 19, false), // mfcr
            };
            prog.push(insn);
        }
        prog.push(b_form(0, false, false));

        let init_regs: [u32; 8] = core::array::from_fn(|_| next_u32());
        let init_xer = next_u32() & 0xE000_007F;
        let init_cr = next_u32();

        let _ = run_differential(
            0x8000,
            |cpu, bus| {
                bus.write_program(0x1000, &prog);
                let st = cpu.state_mut();
                st.pc = 0x1000;
                st.msr = 0;
                st.gpr[1..9].copy_from_slice(&init_regs);
                st.gpr[10] = 0x4000;
                st.xer = init_xer;
                st.cr = init_cr;
            },
            60,
        );
        let _ = trial;
    }
}

#[test]
fn same_page_data_store_does_not_invalidate_disjoint_code_lines() {
    // Code resides at 0x1000..0x1014 (64-byte line 0 of page 1); data writes hit 0x1200 (line 8).
    // Even across 50 loop iterations, writing to 0x1200 must never invalidate or recompile the loop.
    let prog = [
        d_form(32, 3, 1, 0),               // lwz r3, 0(r1)
        d_form(14, 3, 3, 1),               // addi r3, r3, 1
        d_form(36, 3, 1, 0), // stw r3, 0(r1)  -> same 4 KiB page (0x1200), disjoint 64B line
        bc_form(16, 0, -12, false, false), // bdnz -12
        b_form(0, false, false),
    ];
    let (cpu, jit) = run_differential(
        0x4000,
        |cpu, bus| {
            bus.write_program(0x1000, &prog);
            let st = cpu.state_mut();
            st.pc = 0x1000;
            st.gpr[1] = 0x1200;
            st.ctr = 50;
        },
        210,
    );
    assert_eq!(cpu.state().gpr[3], 50);
    assert_eq!(
        jit.invalidation_count(),
        0,
        "data writes on disjoint 64-byte lines of a code page must not trigger SMC invalidations"
    );
    assert_eq!(jit.compile_count(), 2);
    assert!(
        jit.chain_patch_count() >= 1,
        "expected direct block-chaining edge to be patched on loop back-edge"
    );
}

#[test]
fn diff_direct_chaining_multi_block_loop_and_smc_unlinking() {
    // Block A (0x1000..0x100C): adds r3 += 1 (later patched to r3 += 10!), branches to Block B (0x1040).
    // Block B (0x1040..0x105C): decrements CTR; when CTR == 3, patches 0x1000 to `addi r3, r3, 10`
    // and branches back to Block A (0x1000) via a previously chained edge!
    let block_a = [
        d_form(14, 3, 3, 1), // 0x1000: addi r3, r3, 1  (patched mid-loop to addi r3, r3, 10)
        b_form(0x3C, false, false), // 0x1004: b 0x1040
    ];
    let block_b = [
        d_form(11, 0, 4, 3),                 // 0x1040: cmpwi cr0, r4, 3
        d_form(14, 4, 4, -1),                // 0x1044: addi r4, r4, -1
        bc_form(4, 2, 8, false, false),      // 0x1048: bne +8 (skip patch at 0x104C)
        d_form(36, 5, 6, 0),                 // 0x104C: stw r5, 0(r6)  -> patches 0x1000!
        bc_form(16, 0, -0x50, false, false), // 0x1050: bdnz 0x1000 (chained back to Block A!)
        b_form(0, false, false),             // 0x1054: b .
    ];
    let (cpu, jit) = run_differential(
        0x4000,
        |cpu, bus| {
            bus.write_program(0x1000, &block_a);
            bus.write_program(0x1040, &block_b);
            let st = cpu.state_mut();
            st.pc = 0x1000;
            st.gpr[3] = 0;
            st.gpr[4] = 6; // patches when r4 == 3 (after 3 iterations of +1 -> remaining 3 do +10)
            st.gpr[5] = d_form(14, 3, 3, 10);
            st.gpr[6] = 0x1000;
            st.ctr = 6;
        },
        60,
    );
    // 4 iterations of +1 (r4=6,5,4,3; patch happens during iter 4 AFTER 0x1000 ran) + 2 iterations of +10 = 24
    assert_eq!(cpu.state().gpr[3], 24);
    assert!(
        jit.chain_patch_count() >= 2,
        "expected chained multi-block edges to be patched"
    );
    assert!(
        jit.invalidation_count() >= 1,
        "expected cross-block SMC to unlink and invalidate patched Block A"
    );
}

#[test]
fn diff_supervisor_sprs_barriers_and_lmw_stmw() {
    let spr_op = |reg: u32, spr_num: u32, xo10: u32| -> u32 {
        let enc = enc_spr(spr_num);
        x_form(31, reg, enc >> 5, enc & 0x1F, xo10, false)
    };
    let prog = [
        // Seed GPRs + XER (SO|CA)
        d_form(15, 3, 0, 0x1234),
        d_uform(24, 3, 3, 0x5678),
        d_form(14, 28, 0, 100),
        d_form(14, 29, 0, 200),
        d_form(14, 30, 0, 300),
        d_form(14, 31, 0, 400),
        // Supervisor SPRs (`SPRG0..3`, `SRR0`, `SRR1`, `DAR`, `DSISR`) + read-only (`PVR`, `SDR1`)
        spr_op(3, 272, 467),  // mtsprg0 r3
        spr_op(4, 272, 339),  // mfsprg0 r4
        spr_op(28, 275, 467), // mtsprg3 r28
        spr_op(5, 275, 339),  // mfsprg3 r5
        spr_op(29, 26, 467),  // mtsrr0 r29
        spr_op(6, 26, 339),   // mfsrr0 r6
        spr_op(30, 27, 467),  // mtsrr1 r30
        spr_op(7, 27, 339),   // mfsrr1 r7
        spr_op(31, 19, 467),  // mtdar r31
        spr_op(8, 19, 339),   // mfdar r8
        spr_op(3, 18, 467),   // mtdsisr r3
        spr_op(9, 18, 339),   // mfdsisr r9
        spr_op(10, 287, 339), // mfpvr r10
        spr_op(11, 25, 339),  // mfsdr1 r11
        // `mfmsr`, `mfsr`, `mfsrin`, `mcrxr`, `isync`, `dcbt`, `dcbtst`, `sync`, `tlbsync`
        x_form(31, 12, 0, 0, 83, false),      // mfmsr r12
        x_form(31, 13, 5, 0, 595, false),     // mfsr r13, 5
        d_form(15, 14, 0, 0x5000),            // lis r14, 0x5000 (upper nibble 5)
        x_form(31, 15, 0, 14, 659, false),    // mfsrin r15, r14
        x_form(31, 3 << 2, 0, 0, 512, false), // mcrxr cr3
        x_form(19, 0, 0, 0, 150, false),      // isync
        x_form(31, 0, 0, 3, 278, false),      // dcbt r0, r3
        x_form(31, 0, 0, 3, 246, false),      // dcbtst r0, r3
        x_form(31, 0, 0, 0, 598, false),      // sync
        x_form(31, 0, 0, 0, 566, false),      // tlbsync
        // Fast-path aligned single-page `stmw` + `lmw` (including `rA` inside `rD..=31`)
        d_form(14, 29, 0, 0x2000), // li r29, 0x2000
        d_form(47, 28, 29, 0),     // stmw r28, 0(r29) -> stores r28..r31 at 0x2000..0x2010
        d_form(14, 28, 0, 0),      // clobber r28
        d_form(14, 30, 0, 0),      // clobber r30
        d_form(14, 31, 0, 0),      // clobber r31
        d_form(46, 28, 29, 0),     // lmw r28, 0(r29) -> must NOT overwrite r29!
        // Page-crossing `stmw` + `lmw` (0x2FF8..0x3008 -> exercises slow-path fallback)
        d_form(14, 16, 0, 0x2FF8), // li r16, 0x2FF8
        d_form(47, 28, 16, 0),     // stmw r28, 0(r16)
        d_form(14, 28, 0, 1),      // clobber r28..r31
        d_form(14, 30, 0, 2),
        d_form(14, 31, 0, 3),
        d_form(46, 28, 16, 0),   // lmw r28, 0(r16)
        b_form(0, false, false), // b .
    ];
    let (cpu, _) = run_differential(
        0x4000,
        |cpu, bus| {
            bus.write_program(0x1000, &prog);
            let st = cpu.state_mut();
            st.pc = 0x1000;
            st.msr = 0; // supervisor mode
            st.xer = 0xA000_002A;
            st.sdr1 = 0x0010_0007;
            st.sr[5] = 0xCAFE_BABE;
        },
        60,
    );
    assert_eq!(cpu.state().gpr[4], 0x1234_5678);
    assert_eq!(cpu.state().gpr[13], 0xCAFE_BABE);
    assert_eq!(cpu.state().gpr[15], 0xCAFE_BABE);
    assert_eq!(cpu.state().gpr[28], 100);
    assert_eq!(cpu.state().gpr[29], 0x2000);
    assert_eq!(cpu.state().gpr[30], 300);
    assert_eq!(cpu.state().gpr[31], 400);
}

#[test]
fn diff_lwarx_stwcx_and_dcbz_fast_paths() {
    let prog = [
        // 1. `lwarx` + `stwcx.` success (CR0[EQ]=1) and second `stwcx.` failure (CR0[EQ]=0)
        d_form(14, 3, 0, 0x2000),       // li r3, 0x2000
        d_form(14, 4, 0, 0x1234),       // li r4, 0x1234
        d_form(36, 4, 3, 0),            // stw r4, 0(r3)
        x_form(31, 5, 0, 3, 20, false), // lwarx r5, r0, r3
        d_form(14, 6, 5, 1),            // addi r6, r5, 1
        x_form(31, 6, 0, 3, 150, true), // stwcx. r6, r0, r3 -> succeeds!
        x_form(31, 7, 0, 0, 19, false), // mfcr r7
        d_form(14, 8, 6, 99),           // addi r8, r6, 99
        x_form(31, 8, 0, 3, 150, true), // stwcx. r8, r0, r3 -> fails (no reservation)!
        x_form(31, 9, 0, 0, 19, false), // mfcr r9
        d_form(32, 10, 3, 0),           // lwz r10, 0(r3) (must still be 0x1235!)
        // 2. `dcbz` multi-line flush: prefill 0x2040..0x2080, dcbz 0x2040, write word, dcbz 0x2060
        //    (flushes 0x2040 to RAM!), then sync (flushes 0x2060 to RAM!)
        d_form(14, 11, 0, 0x2040),         // li r11, 0x2040
        d_form(14, 12, 0, -1),             // li r12, -1
        d_form(36, 12, 11, 0),             // stw r12, 0(r11)
        d_form(36, 12, 11, 4),             // stw r12, 4(r11)
        d_form(36, 12, 11, 32),            // stw r12, 32(r11)
        x_form(31, 0, 0, 11, 1014, false), // dcbz r0, r11 (zeroes 0x2040..0x2060 in buffer)
        d_form(36, 4, 11, 4),              // stw r4, 4(r11) (writes inside buffered dcbz line!)
        d_form(14, 13, 11, 32),            // addi r13, r11, 32 (0x2060)
        x_form(31, 0, 0, 13, 1014, false), // dcbz r0, r13 (flushes 0x2040..0x2060 to RAM!)
        d_form(32, 14, 11, 0),             // lwz r14, 0(r11) -> 0
        d_form(32, 15, 11, 4),             // lwz r15, 4(r11) -> 0x1234
        d_form(32, 16, 13, 0),             // lwz r16, 0(r13) -> 0 (read from buffered dcbz!)
        x_form(31, 0, 0, 0, 598, false),   // sync -> flushes 0x2060..0x2080 to RAM
        b_form(0, false, false),           // b .
    ];
    let (cpu, _) = run_differential(
        0x4000,
        |cpu, bus| {
            bus.write_program(0x1000, &prog);
            let st = cpu.state_mut();
            st.pc = 0x1000;
            st.msr = 0;
            st.hid0 = 1 << (31 - 17); // HID0[DCE] = 1
        },
        50,
    );
    assert_eq!(cpu.state().gpr[5], 0x1234);
    assert_eq!(cpu.state().gpr[10], 0x1235);
    assert_eq!(cpu.state().gpr[7] >> 28, 0b0010);
    assert_eq!(cpu.state().gpr[9] >> 28, 0b0000);
    assert_eq!(cpu.state().gpr[14], 0);
    assert_eq!(cpu.state().gpr[15], 0x1234);
    assert_eq!(cpu.state().gpr[16], 0);
}

#[test]
fn diff_mftb_and_mftbu_delay_spin_loop_with_dynamic_board_clock() {
    let tbr_op = |rd: u32, tbr: u32| -> u32 {
        let enc = enc_spr(tbr);
        (31 << 26) | (rd << 21) | (enc << 11) | (371 << 1)
    };

    // Modeled directly on NetBSD/macppc's `delay()` 64-bit Timebase spin loop (including
    // a 32-bit TBL -> TBU carry crossing `0x0000_0001_FFFF_FFFE -> 0x0000_0002_0000_0006`).
    let prog = [
        // 0x1000: target TBU in r3 = 2, target TBL in r4 = 6, iteration counter in r5 = 0
        d_form(14, 3, 0, 2), // li r3, 2
        d_form(14, 4, 0, 6), // li r4, 6
        d_form(14, 5, 0, 0), // li r5, 0
        // 0x100C: loop:
        tbr_op(9, 269),                    // mftbu r9
        x_form(31, 0, 9, 3, 32, false),    // cmplw r9, r3
        bc_form(12, 0, -8, false, false),  // blt loop (0x100C)
        bc_form(12, 1, 16, false, false),  // bgt done (0x1028)
        tbr_op(9, 268),                    // mftb r9
        d_form(14, 5, 5, 1),               // addi r5, r5, 1
        x_form(31, 0, 9, 4, 32, false),    // cmplw r9, r4
        bc_form(12, 0, -28, false, false), // blt loop (0x100C)
        // 0x1028: done: read final TBU/TBL into r6/r7
        tbr_op(6, 269),          // mftbu r6
        tbr_op(7, 268),          // mftb r7
        b_form(0, false, false), // b .
    ];

    for tb_div in [14u64, 16u64] {
        let initial_cycles = 1003u64;
        let initial_tb = 0x0000_0001_FFFF_FFFEu64;

        let mut ref_cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        ref_cpu.state_mut().pc = 0x1000;
        ref_cpu.state_mut().msr = 0;
        ref_cpu.state_mut().tb = initial_tb;
        let mut ref_bus = TestBus::new(0x4000);
        ref_bus.write_program(0x1000, &prog);
        let mut ref_cycles = initial_cycles;
        let mut ref_last_tick = initial_cycles / tb_div;

        let mut jit_cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        jit_cpu.state_mut().pc = 0x1000;
        jit_cpu.state_mut().msr = 0;
        jit_cpu.state_mut().tb = initial_tb;
        let mut jit_bus = TestBus::new(0x4000);
        jit_bus.write_program(0x1000, &prog);
        let mut jit_cycles = initial_cycles;
        let mut jit_last_tick = initial_cycles / tb_div;
        let mut jit = Ppc32Jit::with_compile_threshold(0x4000, 1).unwrap();

        // Run 300 total steps in 200-step JIT batches (single batch spans the entire delay loop
        // with direct block chaining and zero exits on mftb/mftbu).
        for _ in 0..300 {
            let _ = ref_cpu.step(&mut ref_bus, &NoIrq);
            ref_cycles += 1;
            let tick = ref_cycles / tb_div;
            if tick > ref_last_tick {
                ref_cpu.tick_timebase(tick - ref_last_tick);
                ref_last_tick = tick;
            }
        }

        let mut jit_done = 0u32;
        while jit_done < 300 {
            let budget = (300 - jit_done).min(200);
            jit_bus.tb_clock = Some((jit_cycles, tb_div));
            let atomic_ram: Vec<core::sync::atomic::AtomicU8> = jit_bus
                .ram
                .iter()
                .map(|&b| core::sync::atomic::AtomicU8::new(b))
                .collect();
            let view = GuestMemoryView {
                ram: &atomic_ram,
                rom: &[],
                rom_phys_base: 0,
            };
            let out = jit.step_block(&mut jit_cpu, &mut jit_bus, &NoIrq, budget, view);
            for (dst, src) in jit_bus.ram.iter_mut().zip(atomic_ram.iter()) {
                *dst = src.load(core::sync::atomic::Ordering::Relaxed);
            }
            jit_cycles += out.cycles_retired;
            let tick = jit_cycles / tb_div;
            if tick > jit_last_tick {
                jit_cpu.tick_timebase(tick - jit_last_tick);
                jit_last_tick = tick;
            }
            jit_done += out.steps_retired;
        }

        assert_eq!(jit_cpu.state(), ref_cpu.state(), "tb_div={tb_div}");
        assert_eq!(jit_cpu.state().pc, 0x1034);
        assert_eq!(jit_cpu.state().gpr[6], 2);
        assert!(jit_cpu.state().gpr[7] >= 6);
        assert!(jit_cpu.state().gpr[5] > 0);
        assert!(jit.chain_patch_count() >= 1);
    }
}

#[test]
fn diff_mfspr_timebase_in_supervisor_and_user_modes() {
    // Linux 6.x reads Timebase via `mfspr rD, 268` (TBL_RO) / `mfspr rD, 269` (TBU_RO)
    // in both supervisor (`MSR[PR]=0`) and user (`MSR[PR]=1`) privilege levels.
    let mfspr_op = |rd: u32, spr_num: u32| -> u32 {
        let enc = enc_spr(spr_num);
        (31 << 26) | (rd << 21) | (enc << 11) | (339 << 1)
    };
    let prog = [
        d_form(14, 3, 0, 1), // 0x1000: li r3, 1 (target TBU)
        d_form(14, 4, 0, 5), // 0x1004: li r4, 5 (target TBL)
        d_form(14, 5, 0, 0), // 0x1008: li r5, 0 (loop counter)
        // 0x100C: loop:
        mfspr_op(9, 269),                  // mfspr r9, 269 (TBU_RO)
        x_form(31, 0, 9, 3, 32, false),    // cmplw r9, r3
        bc_form(12, 0, -8, false, false),  // blt loop
        bc_form(12, 1, 16, false, false),  // bgt done
        mfspr_op(9, 268),                  // mfspr r9, 268 (TBL_RO)
        d_form(14, 5, 5, 1),               // addi r5, r5, 1
        x_form(31, 0, 9, 4, 32, false),    // cmplw r9, r4
        bc_form(12, 0, -28, false, false), // blt loop
        // 0x1028: done:
        mfspr_op(6, 269),        // mfspr r6, 269
        mfspr_op(7, 268),        // mfspr r7, 268
        b_form(0, false, false), // b .
    ];

    for init_msr in [0u32, msr::PR] {
        let tb_div = 14u64;
        let initial_cycles = 500u64;
        let initial_tb = 0x0000_0000_FFFF_FFFEu64;

        let mut ref_cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        ref_cpu.state_mut().pc = 0x1000;
        ref_cpu.state_mut().msr = init_msr;
        ref_cpu.state_mut().tb = initial_tb;
        let mut ref_bus = TestBus::new(0x4000);
        ref_bus.write_program(0x1000, &prog);
        let mut ref_cycles = initial_cycles;
        let mut ref_last_tick = initial_cycles / tb_div;

        let mut jit_cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        jit_cpu.state_mut().pc = 0x1000;
        jit_cpu.state_mut().msr = init_msr;
        jit_cpu.state_mut().tb = initial_tb;
        let mut jit_bus = TestBus::new(0x4000);
        jit_bus.write_program(0x1000, &prog);
        let mut jit_cycles = initial_cycles;
        let mut jit_last_tick = initial_cycles / tb_div;
        let mut jit = Ppc32Jit::with_compile_threshold(0x4000, 1).unwrap();

        for _ in 0..250 {
            let _ = ref_cpu.step(&mut ref_bus, &NoIrq);
            ref_cycles += 1;
            let tick = ref_cycles / tb_div;
            if tick > ref_last_tick {
                ref_cpu.tick_timebase(tick - ref_last_tick);
                ref_last_tick = tick;
            }
        }

        let mut jit_done = 0u32;
        while jit_done < 250 {
            let budget = (250 - jit_done).min(200);
            jit_bus.tb_clock = Some((jit_cycles, tb_div));
            let atomic_ram: Vec<core::sync::atomic::AtomicU8> = jit_bus
                .ram
                .iter()
                .map(|&b| core::sync::atomic::AtomicU8::new(b))
                .collect();
            let view = GuestMemoryView {
                ram: &atomic_ram,
                rom: &[],
                rom_phys_base: 0,
            };
            let out = jit.step_block(&mut jit_cpu, &mut jit_bus, &NoIrq, budget, view);
            for (dst, src) in jit_bus.ram.iter_mut().zip(atomic_ram.iter()) {
                *dst = src.load(core::sync::atomic::Ordering::Relaxed);
            }
            jit_cycles += out.cycles_retired;
            let tick = jit_cycles / tb_div;
            if tick > jit_last_tick {
                jit_cpu.tick_timebase(tick - jit_last_tick);
                jit_last_tick = tick;
            }
            jit_done += out.steps_retired;
        }

        assert_eq!(jit_cpu.state(), ref_cpu.state(), "msr={init_msr:#x}");
        assert_eq!(jit_cpu.state().pc, 0x1034);
        assert_eq!(jit_cpu.state().gpr[6], 1);
        assert!(jit_cpu.state().gpr[7] >= 5);
        assert!(jit_cpu.state().gpr[5] > 0);
        assert!(jit.chain_patch_count() >= 1);
    }
}

#[test]
fn diff_cache_ops_icbi_and_mtmsr_fast_paths() {
    // 1. Supervisor fast-path & slow-path for `dcbst`, `dcbf`, `dcbi`, `icbi`, and `mtmsr`:
    //    - Tight `bdnz` loop scrubbing 8 cache lines with `dcbst`/`dcbf`/`dcbi`/`icbi` (zero exits).
    //    - Active `dcbz` line flushed by `dcbst`, another flushed by `dcbf`, another discarded by `dcbi`.
    //    - `mtmsr` clearing `EE` (`1 -> 0` inline), no-op (`0 -> 0` inline), setting `EE` (`0 -> 1` slow),
    //      and toggling `FP` (`0 -> 1` slow).
    let prog = [
        // 0x1000: scrub 8 cache lines starting at 0x2000 (data page, no compiled code)
        d_form(14, 3, 0, 0x2000),        // li r3, 0x2000
        d_form(14, 4, 0, 8),             // li r4, 8
        x_form(31, 4, 9, 0, 467, false), // mtctr r4
        // 0x100C: loop (20 bytes):
        x_form(31, 0, 0, 3, 54, false),    // dcbst r0, r3
        x_form(31, 0, 0, 3, 86, false),    // dcbf  r0, r3
        x_form(31, 0, 0, 3, 470, false),   // dcbi  r0, r3
        x_form(31, 0, 0, 3, 982, false),   // icbi  r0, r3
        d_form(14, 3, 3, 32),              // addi  r3, r3, 32
        bc_form(16, 0, -20, false, false), // bdnz  0x100C
        // 0x1024: active dcbz + dcbst flush / dcbf flush / dcbi discard
        d_form(14, 5, 0, 0x2400),         // li r5, 0x2400
        d_form(14, 6, 0, 0x1111),         // li r6, 0x1111
        d_form(14, 7, 0, 0x2222),         // li r7, 0x2222
        d_form(36, 7, 5, 0),              // stw r7, 0(r5)   ; sentinel 0x2222 at 0x2400
        d_form(36, 7, 5, 32),             // stw r7, 32(r5)  ; sentinel 0x2222 at 0x2420
        d_form(36, 7, 5, 64),             // stw r7, 64(r5)  ; sentinel 0x2222 at 0x2440
        x_form(31, 0, 0, 5, 1014, false), // dcbz r0, r5     ; buffer 0x2400..0x2420
        d_form(36, 6, 5, 4),              // stw r6, 4(r5)   ; write inside buffer
        x_form(31, 0, 0, 5, 54, false),   // dcbst r0, r5    ; slow path flushes 0x2400
        d_form(14, 8, 5, 32),             // addi r8, r5, 32 ; 0x2420
        x_form(31, 0, 0, 8, 1014, false), // dcbz r0, r8     ; buffer 0x2420..0x2440
        d_form(36, 6, 8, 8),              // stw r6, 8(r8)
        x_form(31, 0, 0, 8, 86, false),   // dcbf r0, r8     ; slow path flushes 0x2420
        d_form(14, 9, 5, 64),             // addi r9, r5, 64 ; 0x2440
        x_form(31, 0, 0, 9, 1014, false), // dcbz r0, r9     ; buffer 0x2440..0x2460
        x_form(31, 0, 0, 9, 470, false),  // dcbi r0, r9     ; slow path discards (keeps 0x2222!)
        d_form(32, 10, 5, 0),             // lwz r10, 0(r5)  -> 0
        d_form(32, 11, 5, 4),             // lwz r11, 4(r5)  -> 0x1111
        d_form(32, 12, 8, 8),             // lwz r12, 8(r8)  -> 0x1111
        d_form(32, 13, 9, 0),             // lwz r13, 0(r9)  -> 0x2222 (discarded!)
        // Supervisor `mtmsr` transitions:
        x_form(31, 14, 0, 0, 83, false),      // mfmsr r14 (EE=1)
        d_uform(28, 14, 15, !msr::EE as u16), // andi. r15, r14, !EE (clears EE)
        x_form(31, 15, 0, 0, 146, false),     // mtmsr r15 (EE: 1 -> 0 fast path)
        x_form(31, 16, 0, 0, 83, false),      // mfmsr r16
        x_form(31, 15, 0, 0, 146, false),     // mtmsr r15 (EE: 0 -> 0 no-op fast path)
        x_form(31, 14, 0, 0, 146, false),     // mtmsr r14 (EE: 0 -> 1 slow path)
        x_form(31, 17, 0, 0, 83, false),      // mfmsr r17
        d_uform(24, 14, 18, msr::FP as u16),  // ori r18, r14, FP
        x_form(31, 18, 0, 0, 146, false),     // mtmsr r18 (FP: 0 -> 1 slow path)
        x_form(31, 19, 0, 0, 83, false),      // mfmsr r19
        b_form(0, false, false),              // b .
    ];

    let (cpu, jit) = run_differential(
        0x4000,
        |cpu, bus| {
            bus.write_program(0x1000, &prog);
            let st = cpu.state_mut();
            st.pc = 0x1000;
            st.msr = msr::EE;
            st.hid0 = 1 << (31 - 17); // HID0[DCE] = 1
        },
        120,
    );
    assert_eq!(cpu.state().gpr[10], 0);
    assert_eq!(cpu.state().gpr[11], 0x1111);
    assert_eq!(cpu.state().gpr[12], 0x1111);
    assert_eq!(cpu.state().gpr[13], 0x2222);
    assert_eq!(cpu.state().gpr[16], 0);
    assert_eq!(cpu.state().gpr[17], msr::EE);
    assert_eq!(cpu.state().gpr[19], msr::EE | msr::FP);
    assert_eq!(jit.invalidation_count(), 0);
    assert!(jit.chain_patch_count() >= 1);

    // 2. User-mode (`MSR[PR]=1`) `dcbi` and `mtmsr` must still trap to Program Privileged (0x700).
    for priv_insn in [
        x_form(31, 0, 0, 3, 470, false), // dcbi r0, r3
        x_form(31, 3, 0, 0, 146, false), // mtmsr r3
    ] {
        let user_prog = [priv_insn, b_form(0, false, false)];
        let handler = [b_form(0, false, false)];
        let (cpu, _) = run_differential(
            0x4000,
            |cpu, bus| {
                bus.write_program(0x1000, &user_prog);
                bus.write_program(0x0700, &handler);
                let st = cpu.state_mut();
                st.pc = 0x1000;
                st.msr = msr::PR;
                st.gpr[3] = 0x2000;
            },
            4,
        );
        assert_eq!(cpu.state().pc, 0x0700);
        assert_eq!(cpu.state().srr0, 0x1000);
    }
}
