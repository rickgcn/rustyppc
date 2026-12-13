//! System linkage, trap, register control, synchronization, and cache/TLB instructions
//! (`MPCFPE32B` Opcodes 3, 17, 19, 31; `MPC750UM §2.3`).

use rustyppc_core::bus::MemoryBus;

use crate::ppc::exception::{self, Exception, msr, program_srr1};
use crate::ppc::exec::{ExecOutcome, bus_fault_to_exc, set_cr_field, translate_err_to_exc};
use crate::ppc::insn::Insn;
use crate::ppc::mmu::{self, AccessKind, TranslateError};
use crate::ppc::profile::Ppc32Profile;
use crate::ppc::spr;
use crate::ppc::state::Ppc32State;
use crate::ppc::tlb::SoftTlb;

const TO_LT_SIGNED: u8 = 0b1_0000;
const TO_GT_SIGNED: u8 = 0b0_1000;
const TO_EQ: u8 = 0b0_0100;
const TO_LT_UNSIGNED: u8 = 0b0_0010;
const TO_GT_UNSIGNED: u8 = 0b0_0001;

/// Executes `twi TO, rA, SIMM` (Opcode 3).
pub(crate) fn exec_twi(state: &Ppc32State, pc: u32, insn: Insn) -> ExecOutcome {
    exec_trap(state.gpr[insn.ra()], insn.simm() as u32, insn.to(), pc)
}

/// Executes `sc` (Opcode 17), delivering [`Exception::SystemCall`] with `SRR0 = pc + 4`.
pub(crate) const fn exec_sc(pc: u32) -> ExecOutcome {
    ExecOutcome::Exception {
        exc: Exception::SystemCall,
        resume_pc: pc.wrapping_add(4),
    }
}

/// Executes supervisor-only `rfi` (Opcode 19, `xo10 = 50`).
///
/// Suppresses post-instruction Trace exceptions (`MPC750UM Table 4-4`).
pub(crate) fn exec_rfi(state: &mut Ppc32State, pc: u32) -> ExecOutcome {
    if let Some(exc) = check_privileged(state, pc) {
        return exc;
    }
    exception::return_from_interrupt(state);
    ExecOutcome::Branch {
        target_pc: state.pc,
        cycles: 1,
        is_branch: false,
        trace_suppressed: true,
    }
}

/// Executes `isync` (Opcode 19, `xo10 = 150`).
///
/// `MPC750` suppresses single-step Trace exceptions on `isync` (`MPC750UM Table 1-5`, `Table 4-4`).
pub(crate) const fn exec_isync() -> ExecOutcome {
    ExecOutcome::Next {
        cycles: 1,
        trace_suppressed: true,
    }
}

/// Dispatches system, control, synchronization, and cache/TLB instructions under Opcode 31.
pub(crate) fn exec_opcode_31<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    match insn.xo10() {
        // tw TO, rA, rB
        4 => exec_trap(state.gpr[insn.ra()], state.gpr[insn.rb()], insn.to(), pc),
        // mfcr rD
        19 => {
            state.gpr[insn.rd()] = state.cr;
            next_one()
        }
        // dcbst rA, rB (Load translation/protection; T=1 is no-op)
        54 => exec_cache_checked(
            state,
            profile,
            pc,
            insn,
            AccessKind::Load,
            CacheOp::Flush,
            bus,
            tlb,
        ),
        // mfmsr rD (supervisor)
        83 => {
            if let Some(exc) = check_privileged(state, pc) {
                return exc;
            }
            state.gpr[insn.rd()] = state.msr;
            next_one()
        }
        // dcbf rA, rB (Load translation/protection; T=1 is no-op)
        86 => exec_cache_checked(
            state,
            profile,
            pc,
            insn,
            AccessKind::Load,
            CacheOp::Flush,
            bus,
            tlb,
        ),
        // mtcrf CRM, rS
        144 => {
            let crm = insn.crm();
            let mut mask = 0u32;
            for i in 0..8u32 {
                if (crm & (0x80 >> i)) != 0 {
                    mask |= 0xF << (28 - i * 4);
                }
            }
            state.cr = (state.cr & !mask) | (state.gpr[insn.rs()] & mask);
            next_one()
        }
        // mtmsr rS (supervisor)
        146 => {
            if let Some(exc) = check_privileged(state, pc) {
                return exc;
            }
            state.msr = state.gpr[insn.rs()] & msr::WRITABLE_MASK;
            next_one()
        }
        // mtsr SR, rS (supervisor)
        210 => {
            if let Some(exc) = check_privileged(state, pc) {
                return exc;
            }
            let sr_idx = insn.sr();
            let val = state.gpr[insn.rs()];
            if state.sr[sr_idx] != val {
                state.sr[sr_idx] = val;
                tlb.invalidate_segment(sr_idx);
            }
            next_one()
        }
        // mtsrin rS, rB (supervisor)
        242 => {
            if let Some(exc) = check_privileged(state, pc) {
                return exc;
            }
            let sr_idx = (state.gpr[insn.rb()] >> 28) as usize;
            let val = state.gpr[insn.rs()];
            if state.sr[sr_idx] != val {
                state.sr[sr_idx] = val;
                tlb.invalidate_segment(sr_idx);
            }
            next_one()
        }
        // dcbtst / dcbt (prefetch hints; never fault)
        246 | 278 => next_one(),
        // tlbie rB (supervisor)
        306 => {
            if let Some(exc) = check_privileged(state, pc) {
                return exc;
            }
            tlb.invalidate_page(state.gpr[insn.rb()]);
            next_one()
        }
        // mfspr rD, SPR
        339 => {
            let spr_num = spr::decode_spr_field(insn.spr_encoded());
            match spr::read(state, profile, spr_num) {
                Ok(val) => {
                    state.gpr[insn.rd()] = val;
                    next_one()
                }
                Err(exc) => ExecOutcome::Exception { exc, resume_pc: pc },
            }
        }
        // mftb rD, TBR (user-accessible Time Base read)
        371 => {
            let tbr = spr::decode_spr_field(insn.spr_encoded());
            match spr::read_tbr(state, tbr) {
                Ok(val) => {
                    state.gpr[insn.rd()] = val;
                    next_one()
                }
                Err(exc) => ExecOutcome::Exception { exc, resume_pc: pc },
            }
        }
        // mtspr SPR, rS
        467 => {
            let spr_num = spr::decode_spr_field(insn.spr_encoded());
            match spr::write(state, profile, spr_num, state.gpr[insn.rs()]) {
                Ok(()) => {
                    if matches!(
                        spr_num,
                        spr::id::SDR1
                            | spr::id::IBAT0U..=spr::id::DBAT3L
                            | spr::id::IBAT4U..=spr::id::DBAT7L
                    ) {
                        tlb.invalidate_all();
                    }
                    next_one()
                }
                Err(exc) => ExecOutcome::Exception { exc, resume_pc: pc },
            }
        }
        // dcbi rA, rB (supervisor; Store translation/protection; T=1 is no-op)
        470 => {
            if let Some(exc) = check_privileged(state, pc) {
                return exc;
            }
            exec_cache_checked(
                state,
                profile,
                pc,
                insn,
                AccessKind::Store,
                CacheOp::Discard,
                bus,
                tlb,
            )
        }
        // mcrxr crfD (copy XER[0..=3] to CR[crfD] and clear XER[0..=3])
        512 => {
            let nib = (state.xer >> 28) & 0xF;
            set_cr_field(state, insn.crfd(), nib);
            state.xer &= 0x0FFF_FFFF;
            next_one()
        }
        // tlbsync (supervisor)
        566 => {
            if let Some(exc) = check_privileged(state, pc) {
                return exc;
            }
            next_one()
        }
        // mfsr rD, SR (supervisor)
        595 => {
            if let Some(exc) = check_privileged(state, pc) {
                return exc;
            }
            state.gpr[insn.rd()] = state.sr[insn.sr()];
            next_one()
        }
        // sync (flushes any buffered write-back dcbz line to memory)
        598 => {
            if let Err(fault) = tlb.flush_dcbz_line(bus) {
                return ExecOutcome::Exception {
                    exc: bus_fault_to_exc(fault),
                    resume_pc: pc,
                };
            }
            next_one()
        }
        // eieio
        854 => next_one(),
        // mfsrin rD, rB (supervisor)
        659 => {
            if let Some(exc) = check_privileged(state, pc) {
                return exc;
            }
            let sr_idx = (state.gpr[insn.rb()] >> 28) as usize;
            state.gpr[insn.rd()] = state.sr[sr_idx];
            next_one()
        }
        // icbi rA, rB (virtual index only on MPC750; never faults)
        982 => next_one(),
        _ => unreachable!(),
    }
}

#[inline]
const fn next_one() -> ExecOutcome {
    ExecOutcome::Next {
        cycles: 1,
        trace_suppressed: false,
    }
}

#[inline]
const fn check_privileged(state: &Ppc32State, pc: u32) -> Option<ExecOutcome> {
    if (state.msr & msr::PR) != 0 {
        Some(ExecOutcome::Exception {
            exc: Exception::Program {
                srr1_flags: program_srr1::PRIVILEGED,
            },
            resume_pc: pc,
        })
    } else {
        None
    }
}

#[inline]
const fn exec_trap(a: u32, b: u32, to: u8, pc: u32) -> ExecOutcome {
    let sa = a as i32;
    let sb = b as i32;
    let triggered = ((to & TO_LT_SIGNED) != 0 && sa < sb)
        || ((to & TO_GT_SIGNED) != 0 && sa > sb)
        || ((to & TO_EQ) != 0 && a == b)
        || ((to & TO_LT_UNSIGNED) != 0 && a < b)
        || ((to & TO_GT_UNSIGNED) != 0 && a > b);
    if triggered {
        ExecOutcome::Exception {
            exc: Exception::Program {
                srr1_flags: program_srr1::TRAP,
            },
            resume_pc: pc,
        }
    } else {
        next_one()
    }
}

#[derive(Clone, Copy)]
enum CacheOp {
    Flush,
    Discard,
}

/// Performs architectural MMU translation/protection checks for `dcbst`, `dcbf`, and `dcbi`.
///
/// Cache operations targeting direct-store (`SR[T] = 1`) segments are architectural no-ops on
/// `MPC750` (`MPC750UM §2.3.5.3.1`, `§2.3.6.3.1`).
#[allow(clippy::too_many_arguments)]
fn exec_cache_checked<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    kind: AccessKind,
    op: CacheOp,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    let base = if insn.ra() == 0 {
        0
    } else {
        state.gpr[insn.ra()]
    };
    let ea = base.wrapping_add(state.gpr[insn.rb()]);
    match mmu::translate_no_dabr(state, profile, ea, kind, bus) {
        Ok(tr) => {
            match op {
                CacheOp::Flush => {
                    if let Err(fault) = tlb.flush_dcbz_if_match(tr.phys.as_u32(), bus) {
                        return ExecOutcome::Exception {
                            exc: bus_fault_to_exc(fault),
                            resume_pc: pc,
                        };
                    }
                }
                CacheOp::Discard => tlb.discard_dcbz_if_match(tr.phys.as_u32()),
            }
            next_one()
        }
        Err(TranslateError::Exception(Exception::Dsi { dsisr, .. }))
            if (dsisr & mmu::dsisr::DIRECT_STORE) != 0 =>
        {
            next_one()
        }
        Err(err) => ExecOutcome::Exception {
            exc: translate_err_to_exc(err),
            resume_pc: pc,
        },
    }
}

#[cfg(test)]
mod tests {
    use rustyppc_core::addr::PhysAddr;
    use rustyppc_core::bus::{BusFault, BusResult, MemoryBus};
    use rustyppc_core::irq::{CpuId, InterruptController, IrqId};
    use rustyppc_core::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable};

    use crate::cpu::StepStatus;
    use crate::ppc::Ppc32Cpu;
    use crate::ppc::exception::{Exception, msr, program_srr1};
    use crate::ppc::exec::{ExecOutcome, XER_CA, XER_OV, XER_SO, cr_field, execute};
    use crate::ppc::insn::Insn;
    use crate::ppc::mmu::dsisr;
    use crate::ppc::mpc750;
    use crate::ppc::spr;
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

    fn enc_twi(to: u8, ra: u32, simm: i16) -> Insn {
        Insn((3 << 26) | (u32::from(to) << 21) | (ra << 16) | u32::from(simm as u16))
    }

    fn enc_x31(a: u32, b: u32, c: u32, xo10: u32) -> Insn {
        Insn((31 << 26) | (a << 21) | (b << 16) | (c << 11) | (xo10 << 1))
    }

    fn enc_spr_field(spr_num: u16) -> u32 {
        let lo = u32::from(spr_num & 0x1F);
        let hi = u32::from((spr_num >> 5) & 0x1F);
        (lo << 5) | hi
    }

    fn enc_spr_op(reg: u32, spr_num: u16, xo10: u32) -> Insn {
        Insn((31 << 26) | (reg << 21) | (enc_spr_field(spr_num) << 11) | (xo10 << 1))
    }

    fn enc_mtcrf(rs: u32, crm: u8) -> Insn {
        Insn((31 << 26) | (rs << 21) | (u32::from(crm) << 12) | (144 << 1))
    }

    #[test]
    fn trap_word_and_immediate_all_conditions() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        // -1 (0xFFFF_FFFF) vs 1: signed < (TO[0]=16) and unsigned > (TO[4]=1) match.
        state.gpr[3] = 0xFFFF_FFFF;
        state.gpr[4] = 1;
        let trap_exc = ExecOutcome::Exception {
            exc: Exception::Program {
                srr1_flags: program_srr1::TRAP,
            },
            resume_pc: 0x1000,
        };
        let next = ExecOutcome::Next {
            cycles: 1,
            trace_suppressed: false,
        };

        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x1000,
                enc_x31(16, 3, 4, 4),
                &mut bus
            ),
            trap_exc
        );
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x1000,
                enc_x31(1, 3, 4, 4),
                &mut bus
            ),
            trap_exc
        );
        // Signed > (8), == (4), unsigned < (2) must not trap.
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x1000,
                enc_x31(8 | 4 | 2, 3, 4, 4),
                &mut bus
            ),
            next
        );

        // twi equal with sign-extended negative SIMM (-1).
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x1000,
                enc_twi(4, 3, -1),
                &mut bus
            ),
            trap_exc
        );
        // twi unsigned < (2): 1 <u 0xFFFF_FFFE (-2) traps, 1 >s -2 traps on signed > (8).
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x1000,
                enc_twi(2, 4, -2),
                &mut bus
            ),
            trap_exc
        );
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x1000,
                enc_twi(8, 4, -2),
                &mut bus
            ),
            trap_exc
        );
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x1000,
                enc_twi(16 | 4 | 1, 4, -2),
                &mut bus
            ),
            next
        );
    }

    #[test]
    fn sc_rfi_and_isync_suppress_single_step_trace() {
        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        let irq = SilentIrq;
        let rfi = (19 << 26) | (50 << 1);
        let isync = (19 << 26) | (150 << 1);
        let sc = (17 << 26) | 2;
        let mut bus = WordBus {
            base: 0xFFF0_0100,
            words: vec![isync, sc, rfi],
        };

        // 1. isync with MSR[SE]=1 must NOT take Trace.
        cpu.state_mut().msr = msr::IP | msr::SE | msr::ME;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().pc, 0xFFF0_0104);

        // 2. sc vectors to 0xFFF0_0C00 with SRR0 = 0xFFF0_0108 and does not take Trace.
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().pc, 0xFFF0_0C00);
        assert_eq!(cpu.state().srr0, 0xFFF0_0108);
        assert_eq!(cpu.state().srr1, msr::IP | msr::SE | msr::ME);

        // 3. rfi restores MSR (with SE=1) and jumps to SRR0 without taking Trace.
        cpu.state_mut().pc = 0xFFF0_0108;
        cpu.state_mut().srr0 = 0xFFF0_0103; // low 2 bits masked by rfi
        cpu.state_mut().msr = msr::IP | msr::SE | msr::ME;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().pc, 0xFFF0_0100);
        assert_eq!(cpu.state().msr, msr::IP | msr::SE | msr::ME);

        // 4. rfi in user mode raises Program(PRIVILEGED).
        let mut bus_noop = NoopBus;
        cpu.state_mut().msr |= msr::PR;
        assert_eq!(
            execute(
                cpu.state_mut(),
                &mpc750::PROFILE,
                0x100,
                Insn(rfi),
                &mut bus_noop
            ),
            ExecOutcome::Exception {
                exc: Exception::Program {
                    srr1_flags: program_srr1::PRIVILEGED,
                },
                resume_pc: 0x100,
            }
        );
    }

    #[test]
    fn msr_sr_cr_xer_and_spr_control_instructions() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        // mtmsr masks reserved bits (e.g. bit 6 / 0x0200_0000), mfmsr reads back masked value.
        state.gpr[3] = 0xFFFF_FFFF;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_x31(3, 0, 0, 146),
            &mut bus,
        );
        assert_eq!(state.msr, msr::WRITABLE_MASK);

        // Clear PR so we stay in supervisor mode for mfmsr / mtsr / mfsr / mtsrin / mfsrin.
        state.msr &= !msr::PR;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_x31(4, 0, 0, 83),
            &mut bus,
        );
        assert_eq!(state.gpr[4], msr::WRITABLE_MASK & !msr::PR);

        // mtsr SR5, r5 ; mfsr r6, SR5
        state.gpr[5] = 0x1234_5678;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_x31(5, 5, 0, 210),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_x31(6, 5, 0, 595),
            &mut bus,
        );
        assert_eq!(state.gpr[6], 0x1234_5678);

        // mtsrin r5, r7 (upper nibble 0xA -> SR10) ; mfsrin r8, r7
        state.gpr[7] = 0xA000_1234;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_x31(5, 0, 7, 242),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_x31(8, 0, 7, 659),
            &mut bus,
        );
        assert_eq!(state.sr[10], 0x1234_5678);
        assert_eq!(state.gpr[8], 0x1234_5678);

        // mtcrf updates only selected CR fields; mfcr reads full CR.
        state.cr = 0x1111_2222;
        state.gpr[9] = 0xABCD_EF09;
        // CRM = 0b1001_0001 -> CR0, CR3, CR7
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_mtcrf(9, 0b1001_0001),
            &mut bus,
        );
        assert_eq!(state.cr, 0xA11D_2229);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_x31(10, 0, 0, 19),
            &mut bus,
        );
        assert_eq!(state.gpr[10], 0xA11D_2229);

        // mcrxr copies XER[0..=3] to CR[crfD] and clears XER[0..=3], preserving XER byte count.
        state.xer = XER_SO | XER_CA | 0x2A;
        assert_eq!(state.xer & XER_OV, 0);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_x31(3 << 2, 0, 0, 512),
            &mut bus,
        );
        assert_eq!(cr_field(state.cr, 3), 0b1010);
        assert_eq!(state.xer, 0x2A);

        // mftb works in user mode; mfmsr / mtmsr / mtsr / tlbie / tlbsync / dcbi fault in user mode.
        state.tb = 0x0011_2233_4455_6677;
        state.msr |= msr::PR;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_spr_op(11, spr::id::TBL_RO, 371),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0x100,
            enc_spr_op(12, spr::id::TBU_RO, 371),
            &mut bus,
        );
        assert_eq!(state.gpr[11], 0x4455_6677);
        assert_eq!(state.gpr[12], 0x0011_2233);

        for xo in [83, 146, 210, 242, 306, 470, 566, 595, 659] {
            assert_eq!(
                execute(
                    &mut state,
                    &mpc750::PROFILE,
                    0x100,
                    enc_x31(0, 0, 0, xo),
                    &mut bus
                ),
                ExecOutcome::Exception {
                    exc: Exception::Program {
                        srr1_flags: program_srr1::PRIVILEGED,
                    },
                    resume_pc: 0x100,
                },
                "xo={xo} must be privileged"
            );
        }
    }

    #[test]
    fn mtspr_dec_msb_transition_fires_decrementer_via_step() {
        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        let irq = SilentIrq;
        let mtspr_dec_r3 = enc_spr_op(3, spr::id::DEC, 467).0;
        let mfspr_r4_dec = enc_spr_op(4, spr::id::DEC, 339).0;
        let mut bus = WordBus {
            base: 0xFFF0_0100,
            words: vec![mtspr_dec_r3, mfspr_r4_dec],
        };

        cpu.state_mut().msr = msr::IP | msr::EE | msr::ME;
        cpu.state_mut().dec = 0x0000_0100;
        cpu.state_mut().gpr[3] = 0x8000_0000;

        // Step 1 executes mtspr DEC, r3 -> latches dec_pending on 0 -> 1 MSB edge.
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().dec, 0x8000_0000);
        assert!(cpu.is_dec_pending());
        assert_eq!(cpu.state().pc, 0xFFF0_0104);

        // Step 2 takes Decrementer exception (0xFFF0_0900) before fetching next instruction.
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().pc, 0xFFF0_0900);
        assert_eq!(cpu.state().srr0, 0xFFF0_0104);
        assert!(!cpu.is_dec_pending());
    }

    #[test]
    fn tlbia_is_illegal_and_cache_ops_check_protection_and_direct_store() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        // tlbia (xo10 = 370) is not implemented on MPC750 -> Program(ILLEGAL).
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x200,
                enc_x31(0, 0, 0, 370),
                &mut bus
            ),
            ExecOutcome::Exception {
                exc: Exception::Program {
                    srr1_flags: program_srr1::ILLEGAL,
                },
                resume_pc: 0x200,
            }
        );

        // Enable data translation with DBAT0 mapping 0x1000_0000 (128 KB, read-only PP=0b11).
        state.msr = msr::DR;
        state.dbat[0].upper = 0x1000_0003; // BEPI=0x1000_0000, BL=0 (128 KB), Vs=1, Vp=1
        state.dbat[0].lower = 0x0000_0003; // BRPN=0, PP=0b11 (read-only)
        state.gpr[3] = 0x1000_0040;

        // dcbst / dcbf act as Load -> succeed on read-only DBAT0.
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x200,
                enc_x31(0, 0, 3, 54),
                &mut bus
            ),
            ExecOutcome::Next {
                cycles: 1,
                trace_suppressed: false,
            }
        );
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x200,
                enc_x31(0, 0, 3, 86),
                &mut bus
            ),
            ExecOutcome::Next {
                cycles: 1,
                trace_suppressed: false,
            }
        );

        // dcbi acts as Store -> raises DSI(PROTECTION | STORE) on read-only DBAT0.
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x200,
                enc_x31(0, 0, 3, 470),
                &mut bus
            ),
            ExecOutcome::Exception {
                exc: Exception::Dsi {
                    dar: 0x1000_0040,
                    dsisr: dsisr::PROTECTION | dsisr::STORE,
                },
                resume_pc: 0x200,
            }
        );

        // Direct-store segment (SR[2] with T=1): dcbf and dcbi silently become no-ops.
        state.sr[2] = 0x8000_0000;
        state.gpr[3] = 0x2000_0080;
        for xo in [54, 86, 470, 246, 278, 982] {
            assert_eq!(
                execute(
                    &mut state,
                    &mpc750::PROFILE,
                    0x200,
                    enc_x31(0, 0, 3, xo),
                    &mut bus
                ),
                ExecOutcome::Next {
                    cycles: 1,
                    trace_suppressed: false,
                },
                "xo={xo} on T=1 must be no-op"
            );
        }
    }
}
