//! Branch and condition-register logical instructions (`MPCFPE32B` Opcodes 16, 18, 19).

use crate::ppc::exception::{Exception, program_srr1};
use crate::ppc::exec::{ExecOutcome, cr_bit, cr_field, set_cr_bit, set_cr_field};
use crate::ppc::insn::Insn;
use crate::ppc::state::Ppc32State;

const BO_IGNORE_COND: u8 = 0b1_0000;
const BO_COND_TRUE: u8 = 0b0_1000;
const BO_IGNORE_CTR: u8 = 0b0_0100;
const BO_CTR_ZERO: u8 = 0b0_0010;

/// Executes unconditional branch (`b`, `ba`, `bl`, `bla`; Opcode 18).
#[inline(always)]
pub(crate) fn exec_b(state: &mut Ppc32State, pc: u32, insn: Insn) -> ExecOutcome {
    if insn.lk() {
        state.lr = pc.wrapping_add(4);
    }
    let disp = insn.li() as u32;
    let target_pc = if insn.aa() {
        disp
    } else {
        pc.wrapping_add(disp)
    };
    ExecOutcome::Branch {
        target_pc,
        cycles: 1,
        is_branch: true,
        trace_suppressed: false,
    }
}

/// Executes conditional branch (`bc`, `bca`, `bcl`, `bcla`; Opcode 16).
///
/// Updates `LR` unconditionally when `LK = 1` and decrements `CTR` whenever `BO[2] = 0`, even if
/// the branch is not taken (`MPCFPE32B §8.2`). Always returns [`ExecOutcome::Branch`] with
/// `is_branch: true` so `MSR[BE]` triggers on both taken and not-taken branches.
#[inline(always)]
pub(crate) fn exec_bc(state: &mut Ppc32State, pc: u32, insn: Insn) -> ExecOutcome {
    let next_pc = pc.wrapping_add(4);
    if insn.lk() {
        state.lr = next_pc;
    }
    let target_pc = if eval_ctr_and_cond(state, insn.bo(), insn.bi()) {
        let disp = insn.bd() as u32;
        if insn.aa() {
            disp
        } else {
            pc.wrapping_add(disp)
        }
    } else {
        next_pc
    };
    ExecOutcome::Branch {
        target_pc,
        cycles: 1,
        is_branch: true,
        trace_suppressed: false,
    }
}

/// Executes branch and CR-logical XL-form instructions under Opcode 19.
///
/// System XL-form instructions (`rfi`, `isync`) are routed to [`crate::ppc::exec::system`] by the
/// top-level dispatcher before reaching this function.
pub(crate) fn exec_opcode_19(state: &mut Ppc32State, pc: u32, insn: Insn) -> ExecOutcome {
    match insn.xo10() {
        // mcrf crfD, crfS
        0 => {
            let nib = cr_field(state.cr, insn.crfs());
            set_cr_field(state, insn.crfd(), nib);
            ExecOutcome::Next {
                cycles: 1,
                trace_suppressed: false,
            }
        }
        // bclr / bclrl
        16 => {
            let next_pc = pc.wrapping_add(4);
            let old_lr = state.lr;
            let taken = eval_ctr_and_cond(state, insn.bo(), insn.bi());
            if insn.lk() {
                state.lr = next_pc;
            }
            let target_pc = if taken { old_lr & !3 } else { next_pc };
            ExecOutcome::Branch {
                target_pc,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        }
        // bcctr / bcctrl (`BO[2] = 0` is ignored without modifying CTR, matching MPCFPE32B §8.2)
        528 => {
            let next_pc = pc.wrapping_add(4);
            let taken = eval_cond(state.cr, insn.bo(), insn.bi());
            if insn.lk() {
                state.lr = next_pc;
            }
            let target_pc = if taken { state.ctr & !3 } else { next_pc };
            ExecOutcome::Branch {
                target_pc,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        }
        // Condition register logical instructions
        xo @ (33 | 129 | 193 | 225 | 257 | 289 | 417 | 449) => {
            let a = cr_bit(state.cr, insn.crba());
            let b = cr_bit(state.cr, insn.crbb());
            let res = match xo {
                33 => !(a || b),  // crnor
                129 => a && !b,   // crandc
                193 => a ^ b,     // crxor
                225 => !(a && b), // crnand
                257 => a && b,    // crand
                289 => !(a ^ b),  // creqv
                417 => a || !b,   // crorc
                449 => a || b,    // cror
                _ => unreachable!(),
            };
            set_cr_bit(state, insn.crbd(), res);
            ExecOutcome::Next {
                cycles: 1,
                trace_suppressed: false,
            }
        }
        _ => ExecOutcome::Exception {
            exc: Exception::Program {
                srr1_flags: program_srr1::ILLEGAL,
            },
            resume_pc: pc,
        },
    }
}

#[inline]
const fn eval_cond(cr: u32, bo: u8, bi: u8) -> bool {
    if (bo & BO_IGNORE_COND) != 0 {
        true
    } else {
        cr_bit(cr, bi) == ((bo & BO_COND_TRUE) != 0)
    }
}

#[inline]
fn eval_ctr_and_cond(state: &mut Ppc32State, bo: u8, bi: u8) -> bool {
    let ctr_ok = if (bo & BO_IGNORE_CTR) != 0 {
        true
    } else {
        state.ctr = state.ctr.wrapping_sub(1);
        (state.ctr != 0) ^ ((bo & BO_CTR_ZERO) != 0)
    };
    ctr_ok && eval_cond(state.cr, bo, bi)
}

#[cfg(test)]
mod tests {
    use rustyppc_core::addr::PhysAddr;
    use rustyppc_core::bus::{BusFault, BusResult, MemoryBus};
    use rustyppc_core::irq::{CpuId, InterruptController, IrqId};
    use rustyppc_core::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable};

    use crate::cpu::StepStatus;
    use crate::ppc::Ppc32Cpu;
    use crate::ppc::exception::msr;
    use crate::ppc::exec::{ExecOutcome, cr_bit, cr_field, execute, set_cr_bit, set_cr_field};
    use crate::ppc::insn::Insn;
    use crate::ppc::mpc750;
    use crate::ppc::state::Ppc32State;

    struct NoopBus;

    impl MemoryBus for NoopBus {
        fn read_u8(&mut self, _addr: PhysAddr) -> BusResult<u8> {
            Err(BusFault::Unmapped)
        }
        fn read_u16(&mut self, _addr: PhysAddr) -> BusResult<u16> {
            Err(BusFault::Unmapped)
        }
        fn read_u32(&mut self, _addr: PhysAddr) -> BusResult<u32> {
            Err(BusFault::Unmapped)
        }
        fn read_u64(&mut self, _addr: PhysAddr) -> BusResult<u64> {
            Err(BusFault::Unmapped)
        }
        fn write_u8(&mut self, _addr: PhysAddr, _val: u8) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u16(&mut self, _addr: PhysAddr, _val: u16) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u32(&mut self, _addr: PhysAddr, _val: u32) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u64(&mut self, _addr: PhysAddr, _val: u64) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
    }

    struct WordBus {
        base: u32,
        words: Vec<u32>,
    }

    impl MemoryBus for WordBus {
        fn read_u8(&mut self, _addr: PhysAddr) -> BusResult<u8> {
            Err(BusFault::Unmapped)
        }
        fn read_u16(&mut self, _addr: PhysAddr) -> BusResult<u16> {
            Err(BusFault::Unmapped)
        }
        fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
            let pa = addr.as_u32();
            if pa < self.base || !(pa - self.base).is_multiple_of(4) {
                return Err(BusFault::Unmapped);
            }
            let idx = ((pa - self.base) / 4) as usize;
            self.words.get(idx).copied().ok_or(BusFault::Unmapped)
        }
        fn read_u64(&mut self, _addr: PhysAddr) -> BusResult<u64> {
            Err(BusFault::Unmapped)
        }
        fn write_u8(&mut self, _addr: PhysAddr, _val: u8) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u16(&mut self, _addr: PhysAddr, _val: u16) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u32(&mut self, _addr: PhysAddr, _val: u32) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u64(&mut self, _addr: PhysAddr, _val: u64) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
    }

    struct SilentIrq;

    impl Snapshotable for SilentIrq {
        fn snapshot_id(&self) -> &'static str {
            "test.silent_irq"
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

    impl InterruptController for SilentIrq {
        fn is_pending_for(&self, _cpu: CpuId) -> bool {
            false
        }
        fn acknowledge(&mut self, _cpu: CpuId) -> Option<IrqId> {
            None
        }
        fn reset(&mut self, _hard: bool) {}
    }

    fn enc_b(disp: i32, aa: bool, lk: bool) -> Insn {
        Insn((18 << 26) | ((disp as u32) & 0x03FF_FFFC) | ((aa as u32) << 1) | (lk as u32))
    }

    fn enc_bc(bo: u8, bi: u8, disp: i16, aa: bool, lk: bool) -> Insn {
        Insn(
            (16 << 26)
                | (u32::from(bo) << 21)
                | (u32::from(bi) << 16)
                | ((disp as u16 as u32) & 0xFFFC)
                | ((aa as u32) << 1)
                | (lk as u32),
        )
    }

    fn enc_xl_branch(bo: u8, bi: u8, xo10: u32, lk: bool) -> Insn {
        Insn((19 << 26) | (u32::from(bo) << 21) | (u32::from(bi) << 16) | (xo10 << 1) | (lk as u32))
    }

    fn enc_cr_logic(crbd: u8, crba: u8, crbb: u8, xo10: u32) -> Insn {
        Insn(
            (19 << 26)
                | (u32::from(crbd) << 21)
                | (u32::from(crba) << 16)
                | (u32::from(crbb) << 11)
                | (xo10 << 1),
        )
    }

    fn enc_mcrf(crfd: u8, crfs: u8) -> Insn {
        Insn((19 << 26) | (u32::from(crfd) << 23) | (u32::from(crfs) << 18))
    }

    #[test]
    fn unconditional_branch_relative_absolute_and_link() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        // b -16 from 0x1000 -> 0x0FF0, LR untouched.
        state.lr = 0xDEAD_BEEF;
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x1000,
            enc_b(-16, false, false),
            &mut bus,
        );
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x0FF0,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );
        assert_eq!(state.lr, 0xDEAD_BEEF);

        // bl +0x200 from 0x1000 -> 0x1200, LR = 0x1004.
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x1000,
            enc_b(0x200, false, true),
            &mut bus,
        );
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x1200,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );
        assert_eq!(state.lr, 0x1004);

        // bla -0x1000 (sign-extended negative absolute address = 0xFFFF_F000).
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x1000,
            enc_b(-0x1000, true, true),
            &mut bus,
        );
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0xFFFF_F000,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );
        assert_eq!(state.lr, 0x1004);
    }

    #[test]
    fn conditional_branch_bo_matrix_ctr_and_unconditional_lr() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        // beq (BO=12, BI=2) not taken with LK=1: PC falls through, LR still updated!
        state.cr = 0;
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x2000,
            enc_bc(12, 2, 0x40, false, true),
            &mut bus,
        );
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x2004,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );
        assert_eq!(state.lr, 0x2004);

        // Set CR0[EQ] (bit 2) -> beq now taken.
        set_cr_bit(&mut state, 2, true);
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x2000,
            enc_bc(12, 2, 0x40, false, false),
            &mut bus,
        );
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x2040,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );

        // bdnz (BO=16, BI=0): CTR=2 -> 1 (taken), then 1 -> 0 (not taken).
        state.ctr = 2;
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x3000,
            enc_bc(16, 0, -8, false, false),
            &mut bus,
        );
        assert_eq!(state.ctr, 1);
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x2FF8,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );

        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x3000,
            enc_bc(16, 0, -8, false, false),
            &mut bus,
        );
        assert_eq!(state.ctr, 0);
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x3004,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );

        // bdzf (BO=2, BI=2): decrements CTR even when CR[2] fails the FALSE check.
        state.ctr = 1;
        set_cr_bit(&mut state, 2, true);
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x4000,
            enc_bc(2, 2, 0x100, true, false),
            &mut bus,
        );
        assert_eq!(state.ctr, 0);
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x4004,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );

        // Now with CR[2] = false and CTR = 1 -> 0, bdzfa takes absolute target 0x100.
        state.ctr = 1;
        set_cr_bit(&mut state, 2, false);
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x4000,
            enc_bc(2, 2, 0x100, true, false),
            &mut bus,
        );
        assert_eq!(state.ctr, 0);
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x0100,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );
    }

    #[test]
    fn bclr_and_bcctr_mask_low_bits_and_preserve_order() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        // blrl (BO=20, BI=0, xo10=16, LK=1): jumps to old LR & !3, writes PC+4 to LR.
        state.lr = 0x0010_0023;
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x0000_5000,
            enc_xl_branch(20, 0, 16, true),
            &mut bus,
        );
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x0010_0020,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );
        assert_eq!(state.lr, 0x0000_5004);

        // bctrl (BO=20, BI=0, xo10=528, LK=1): jumps to CTR & !3, writes PC+4 to LR.
        state.ctr = 0x0020_0047;
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x0000_6000,
            enc_xl_branch(20, 0, 528, true),
            &mut bus,
        );
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x0020_0044,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );
        assert_eq!(state.lr, 0x0000_6004);

        // bcctr with BO[2]=0 (BO=16): does not decrement CTR, still evaluates cond_ok (true).
        state.ctr = 0x0030_0008;
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x0000_7000,
            enc_xl_branch(16, 0, 528, false),
            &mut bus,
        );
        assert_eq!(state.ctr, 0x0030_0008);
        assert_eq!(
            out,
            ExecOutcome::Branch {
                target_pc: 0x0030_0008,
                cycles: 1,
                is_branch: true,
                trace_suppressed: false,
            }
        );
    }

    #[test]
    fn mcrf_and_all_eight_cr_logical_ops() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        set_cr_field(&mut state, 5, 0b1010);
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_mcrf(2, 5),
            &mut bus,
        );
        assert_eq!(
            out,
            ExecOutcome::Next {
                cycles: 1,
                trace_suppressed: false,
            }
        );
        assert_eq!(cr_field(state.cr, 2), 0b1010);
        assert_eq!(cr_field(state.cr, 5), 0b1010);

        type CrLogicFn = fn(bool, bool) -> bool;
        let ops: [(u32, CrLogicFn); 8] = [
            (33, |a, b| !(a || b)),
            (129, |a, b| a && !b),
            (193, |a, b| a ^ b),
            (225, |a, b| !(a && b)),
            (257, |a, b| a && b),
            (289, |a, b| !(a ^ b)),
            (417, |a, b| a || !b),
            (449, |a, b| a || b),
        ];

        for (xo, expected_fn) in ops {
            for a in [false, true] {
                for b in [false, true] {
                    state.cr = 0;
                    set_cr_bit(&mut state, 4, a);
                    set_cr_bit(&mut state, 5, b);
                    let out = execute(
                        &mut state,
                        &mpc750::PROFILE,
                        0x100,
                        enc_cr_logic(7, 4, 5, xo),
                        &mut bus,
                    );
                    assert_eq!(
                        out,
                        ExecOutcome::Next {
                            cycles: 1,
                            trace_suppressed: false,
                        }
                    );
                    assert_eq!(
                        cr_bit(state.cr, 7),
                        expected_fn(a, b),
                        "xo={xo} a={a} b={b}"
                    );
                }
            }
        }
    }

    #[test]
    fn branch_trace_enable_fires_on_taken_and_not_taken_branches_only() {
        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        let irq = SilentIrq;
        let mut bus = WordBus {
            base: 0xFFF0_0100,
            words: vec![
                // 0xFFF0_0100: crxor 0, 0, 0 (not a branch -> no BE trace)
                enc_cr_logic(0, 0, 0, 193).0,
                // 0xFFF0_0104: beq +8 (not taken since CR0[EQ]=0 -> BE trace with SRR0=0xFFF0_0108)
                enc_bc(12, 2, 8, false, false).0,
                // 0xFFF0_0108: b +8 (taken -> BE trace with SRR0=0xFFF0_0110)
                enc_b(8, false, false).0,
            ],
        };

        // Enable BE (branch trace) without SE (single-step).
        cpu.state_mut().msr = msr::IP | msr::BE | msr::ME;

        // 1. crxor advances normally without Trace.
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().pc, 0xFFF0_0104);

        // 2. Not-taken conditional branch still triggers Trace (SRR0 = fall-through PC).
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().pc, 0xFFF0_0D00);
        assert_eq!(cpu.state().srr0, 0xFFF0_0108);

        // 3. Taken branch triggers Trace (SRR0 = branch target PC).
        cpu.state_mut().pc = 0xFFF0_0108;
        cpu.state_mut().msr = msr::IP | msr::BE | msr::ME;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().pc, 0xFFF0_0D00);
        assert_eq!(cpu.state().srr0, 0xFFF0_0110);
    }
}
