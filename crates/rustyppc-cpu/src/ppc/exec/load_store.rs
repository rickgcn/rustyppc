//! 32-bit `PowerPC` integer load/store, multiple, string, atomic reservation, and `dcbz`
//! instructions (`MPCFPE32B §8.2`, `MPC750UM §4.5.6`).

use rustyppc_core::bus::MemoryBus;

use crate::ppc::exception::{Exception, msr};
use crate::ppc::exec::{
    ExecOutcome, XER_SO, alignment_dsisr, bus_fault_to_exc, load_u8_tlb, load_u16_tlb,
    load_u32_tlb, set_cr_field, store_u8_tlb, store_u16_tlb, store_u32_tlb, translate_err_to_exc,
};
use crate::ppc::insn::Insn;
use crate::ppc::mmu::{self, TranslateError};
use crate::ppc::profile::Ppc32Profile;
use crate::ppc::state::Ppc32State;
use crate::ppc::tlb::SoftTlb;

/// `HID0[DCE]` (Data Cache Enable, MSB-0 bit 17; `MPC750UM Table 2-4`).
const HID0_DCE: u32 = 1 << (31 - 17);

/// Executes D-form scalar integer load/store instructions (Opcodes `32..=45`).
#[inline]
pub(crate) fn exec_scalar_d<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    let opcd = insn.opcd();
    let update = matches!(opcd, 33 | 35 | 37 | 39 | 41 | 43 | 45);
    let ea = d_form_ea(state, insn, update);

    let res = match opcd {
        // lwz / lwzu
        32 | 33 => load_u32_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.gpr[insn.rd()] = v;
        }),
        // lbz / lbzu
        34 | 35 => load_u8_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.gpr[insn.rd()] = u32::from(v);
        }),
        // stw / stwu
        36 | 37 => store_u32_tlb(state, profile, ea, state.gpr[insn.rs()], bus, tlb),
        // stb / stbu
        38 | 39 => store_u8_tlb(state, profile, ea, state.gpr[insn.rs()] as u8, bus, tlb),
        // lhz / lhzu
        40 | 41 => load_u16_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.gpr[insn.rd()] = u32::from(v);
        }),
        // lha / lhau
        42 | 43 => load_u16_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.gpr[insn.rd()] = i32::from(v as i16) as u32;
        }),
        // sth / sthu
        44 | 45 => store_u16_tlb(state, profile, ea, state.gpr[insn.rs()] as u16, bus, tlb),
        _ => unreachable!(),
    };

    match res {
        Ok(()) => {
            if update {
                state.gpr[insn.ra()] = ea;
            }
            next_one()
        }
        Err(exc) => ExecOutcome::Exception { exc, resume_pc: pc },
    }
}

/// Executes `lmw rD, d(rA)` (Opcode 46).
pub(crate) fn exec_lmw<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    let ea = d_form_ea(state, insn, false);
    if (state.msr & msr::LE) != 0 || (ea & 3) != 0 {
        return alignment_exc(ea, insn, pc);
    }

    let start = insn.rd();
    let ra = insn.ra();
    let mut vals = [0u32; 32];
    let mut cur_ea = ea;
    for slot in &mut vals[start..32] {
        match load_u32_tlb(state, profile, cur_ea, bus, tlb) {
            Ok(v) => *slot = v,
            Err(exc) => return ExecOutcome::Exception { exc, resume_pc: pc },
        }
        cur_ea = cur_ea.wrapping_add(4);
    }
    for (reg, &val) in vals.iter().enumerate().skip(start) {
        if ra == 0 || reg != ra {
            state.gpr[reg] = val;
        }
    }
    next_one()
}

/// Executes `stmw rS, d(rA)` (Opcode 47).
pub(crate) fn exec_stmw<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    let ea = d_form_ea(state, insn, false);
    if (state.msr & msr::LE) != 0 || (ea & 3) != 0 {
        return alignment_exc(ea, insn, pc);
    }

    let start = insn.rs();
    let mut cur_ea = ea;
    for reg in start..32 {
        if let Err(exc) = store_u32_tlb(state, profile, cur_ea, state.gpr[reg], bus, tlb) {
            return ExecOutcome::Exception { exc, resume_pc: pc };
        }
        cur_ea = cur_ea.wrapping_add(4);
    }
    next_one()
}

/// Dispatches indexed integer load/store, byte-reverse, string, atomic, and `dcbz` instructions
/// under Opcode 31.
#[inline]
pub(crate) fn try_exec_opcode_31<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Option<ExecOutcome> {
    let xo = insn.xo10();
    match xo {
        // lwarx rD, rA, rB
        20 => Some(exec_lwarx(state, profile, pc, insn, bus, tlb)),
        // stwcx. rS, rA, rB (requires Rc = 1)
        150 if insn.rc() => Some(exec_stwcx(state, profile, pc, insn, bus, tlb)),
        // Scalar indexed loads/stores (normal, update, and byte-reverse)
        23 | 55 | 87 | 119 | 151 | 183 | 215 | 247 | 279 | 311 | 343 | 375 | 407 | 439 | 534
        | 662 | 790 | 918 => Some(exec_scalar_x(state, profile, pc, insn, xo, bus, tlb)),
        // lswx rD, rA, rB
        533 => {
            let ea = x_form_ea(state, insn, false);
            let count = (state.xer & 0x7F) as usize;
            Some(exec_load_string(
                state, profile, pc, insn, ea, count, bus, tlb,
            ))
        }
        // lswi rD, rA, NB
        597 => {
            let ea = if insn.ra() == 0 {
                0
            } else {
                state.gpr[insn.ra()]
            };
            let nb = insn.rb();
            let count = if nb == 0 { 32 } else { nb };
            Some(exec_load_string(
                state, profile, pc, insn, ea, count, bus, tlb,
            ))
        }
        // stswx rS, rA, rB
        661 => {
            let ea = x_form_ea(state, insn, false);
            let count = (state.xer & 0x7F) as usize;
            Some(exec_store_string(
                state, profile, pc, insn, ea, count, bus, tlb,
            ))
        }
        // stswi rS, rA, NB
        725 => {
            let ea = if insn.ra() == 0 {
                0
            } else {
                state.gpr[insn.ra()]
            };
            let nb = insn.rb();
            let count = if nb == 0 { 32 } else { nb };
            Some(exec_store_string(
                state, profile, pc, insn, ea, count, bus, tlb,
            ))
        }
        // dcbz rA, rB
        1014 => Some(exec_dcbz(state, profile, pc, insn, bus, tlb)),
        _ => None,
    }
}

#[inline]
fn exec_scalar_x<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    xo: u32,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    let update = matches!(xo, 55 | 119 | 183 | 247 | 311 | 375 | 439);
    let ea = x_form_ea(state, insn, update);

    let res = match xo {
        // lwzx / lwzux
        23 | 55 => load_u32_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.gpr[insn.rd()] = v;
        }),
        // lbzx / lbzux
        87 | 119 => load_u8_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.gpr[insn.rd()] = u32::from(v);
        }),
        // stwx / stwux
        151 | 183 => store_u32_tlb(state, profile, ea, state.gpr[insn.rs()], bus, tlb),
        // stbx / stbux
        215 | 247 => store_u8_tlb(state, profile, ea, state.gpr[insn.rs()] as u8, bus, tlb),
        // lhzx / lhzux
        279 | 311 => load_u16_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.gpr[insn.rd()] = u32::from(v);
        }),
        // lhax / lhaux
        343 | 375 => load_u16_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.gpr[insn.rd()] = i32::from(v as i16) as u32;
        }),
        // sthx / sthux
        407 | 439 => store_u16_tlb(state, profile, ea, state.gpr[insn.rs()] as u16, bus, tlb),
        // lwbrx
        534 => load_u32_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.gpr[insn.rd()] = v.swap_bytes();
        }),
        // stwbrx
        662 => store_u32_tlb(
            state,
            profile,
            ea,
            state.gpr[insn.rs()].swap_bytes(),
            bus,
            tlb,
        ),
        // lhbrx
        790 => load_u16_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.gpr[insn.rd()] = u32::from(v.swap_bytes());
        }),
        // sthbrx
        918 => store_u16_tlb(
            state,
            profile,
            ea,
            (state.gpr[insn.rs()] as u16).swap_bytes(),
            bus,
            tlb,
        ),
        _ => unreachable!(),
    };

    match res {
        Ok(()) => {
            if update {
                state.gpr[insn.ra()] = ea;
            }
            next_one()
        }
        Err(exc) => ExecOutcome::Exception { exc, resume_pc: pc },
    }
}

fn exec_lwarx<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    let ea = x_form_ea(state, insn, false);
    if (ea & 3) != 0 {
        return alignment_exc(ea, insn, pc);
    }
    let pa = match tlb.translate_load(state, profile, ea, bus) {
        Ok(pa) => pa,
        Err(err) => {
            return ExecOutcome::Exception {
                exc: translate_err_to_exc(err),
                resume_pc: pc,
            };
        }
    };
    if let Err(fault) = tlb.flush_dcbz_if_match(pa.as_u32(), bus) {
        return ExecOutcome::Exception {
            exc: bus_fault_to_exc(fault),
            resume_pc: pc,
        };
    }
    let val = match bus.read_u32(pa) {
        Ok(v) => v,
        Err(fault) => {
            return ExecOutcome::Exception {
                exc: bus_fault_to_exc(fault),
                resume_pc: pc,
            };
        }
    };
    state.reservation = Some(pa.as_u32());
    state.gpr[insn.rd()] = val;
    next_one()
}

fn exec_stwcx<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    let ea = x_form_ea(state, insn, false);
    if (ea & 3) != 0 {
        return alignment_exc(ea, insn, pc);
    }
    let tr = match tlb.translate_store(state, profile, ea, bus) {
        Ok(tr) => tr,
        Err(err) => {
            return ExecOutcome::Exception {
                exc: translate_err_to_exc(err),
                resume_pc: pc,
            };
        }
    };

    let granule_mask = !(u32::from(profile.cache_line_size) - 1);
    let reserved = state.reservation.take();
    let matched = matches!(
        reserved,
        Some(res_pa) if (res_pa & granule_mask) == (tr.phys.as_u32() & granule_mask)
    );

    if matched {
        if let Err(fault) = tlb.flush_dcbz_if_match(tr.phys.as_u32(), bus) {
            return ExecOutcome::Exception {
                exc: bus_fault_to_exc(fault),
                resume_pc: pc,
            };
        }
        if let Err(fault) = bus.write_u32(tr.phys, state.gpr[insn.rs()]) {
            return ExecOutcome::Exception {
                exc: bus_fault_to_exc(fault),
                resume_pc: pc,
            };
        }
    }

    let mut cr0 = if matched { 0b0010 } else { 0b0000 };
    if (state.xer & XER_SO) != 0 {
        cr0 |= 0b0001;
    }
    set_cr_field(state, 0, cr0);
    next_one()
}

#[allow(clippy::too_many_arguments)]
fn exec_load_string<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    ea: u32,
    count: usize,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    if (state.msr & msr::LE) != 0 {
        return alignment_exc(ea, insn, pc);
    }
    if count == 0 {
        return next_one();
    }

    let mut bytes = [0u8; 128];
    for (i, slot) in bytes[..count].iter_mut().enumerate() {
        match load_u8_tlb(state, profile, ea.wrapping_add(i as u32), bus, tlb) {
            Ok(b) => *slot = b,
            Err(exc) => return ExecOutcome::Exception { exc, resume_pc: pc },
        }
    }

    let mut reg = insn.rd();
    let mut offset = 0usize;
    while offset < count {
        let mut word = 0u32;
        for byte_idx in 0..4 {
            if offset + byte_idx < count {
                word |= u32::from(bytes[offset + byte_idx]) << (24 - byte_idx * 8);
            }
        }
        state.gpr[reg] = word;
        reg = (reg + 1) & 31;
        offset += 4;
    }
    next_one()
}

#[allow(clippy::too_many_arguments)]
fn exec_store_string<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    ea: u32,
    count: usize,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    if (state.msr & msr::LE) != 0 {
        return alignment_exc(ea, insn, pc);
    }
    if count == 0 {
        return next_one();
    }

    let mut reg = insn.rs();
    let mut shift = 24u32;
    for i in 0..count {
        let byte = (state.gpr[reg] >> shift) as u8;
        if let Err(exc) = store_u8_tlb(state, profile, ea.wrapping_add(i as u32), byte, bus, tlb) {
            return ExecOutcome::Exception { exc, resume_pc: pc };
        }
        if shift == 0 {
            shift = 24;
            reg = (reg + 1) & 31;
        } else {
            shift -= 8;
        }
    }
    next_one()
}

/// Executes `dcbz rA, rB` (`MPC750UM Table 2-53`, `§4.5.6`).
///
/// Raises an Alignment exception if the data cache is disabled (`HID0[DCE] = 0`) or the target
/// page is write-through (`W = 1`) or cache-inhibited (`I = 1`). Direct-store segments (`SR[T] = 1`)
/// are architectural no-ops.
fn exec_dcbz<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    let ea = x_form_ea(state, insn, false);
    if (state.hid0 & HID0_DCE) == 0 {
        return alignment_exc(ea, insn, pc);
    }

    let line_size = u32::from(profile.cache_line_size);
    let line_ea = ea & !(line_size - 1);
    let tr = match tlb.translate_store(state, profile, line_ea, bus) {
        Ok(tr) => tr,
        Err(TranslateError::Exception(Exception::Dsi { dsisr, .. }))
            if (dsisr & mmu::dsisr::DIRECT_STORE) != 0 =>
        {
            return next_one();
        }
        Err(err) => {
            return ExecOutcome::Exception {
                exc: translate_err_to_exc(err),
                resume_pc: pc,
            };
        }
    };

    if tr.wimg.write_through() || tr.wimg.cache_inhibited() {
        return alignment_exc(ea, insn, pc);
    }

    let base_pa = tr.phys.as_u32();
    if let Err(fault) = tlb.alloc_dcbz_line(base_pa, bus) {
        return ExecOutcome::Exception {
            exc: bus_fault_to_exc(fault),
            resume_pc: pc,
        };
    }
    next_one()
}

#[inline(always)]
fn d_form_ea(state: &Ppc32State, insn: Insn, update: bool) -> u32 {
    let base = if !update && insn.ra() == 0 {
        0
    } else {
        state.gpr[insn.ra()]
    };
    base.wrapping_add(insn.simm() as u32)
}

#[inline(always)]
fn x_form_ea(state: &Ppc32State, insn: Insn, update: bool) -> u32 {
    let base = if !update && insn.ra() == 0 {
        0
    } else {
        state.gpr[insn.ra()]
    };
    base.wrapping_add(state.gpr[insn.rb()])
}

#[inline]
const fn alignment_exc(dar: u32, insn: Insn, pc: u32) -> ExecOutcome {
    ExecOutcome::Exception {
        exc: Exception::Alignment {
            dar,
            dsisr: alignment_dsisr(insn),
        },
        resume_pc: pc,
    }
}

#[inline]
const fn next_one() -> ExecOutcome {
    ExecOutcome::Next {
        cycles: 1,
        trace_suppressed: false,
    }
}

#[cfg(test)]
mod tests {
    use rustyppc_core::addr::PhysAddr;
    use rustyppc_core::bus::{BusFault, BusResult, MemoryBus};
    use rustyppc_core::irq::CpuId;

    use crate::ppc::Ppc32Cpu;
    use crate::ppc::exception::{Exception, msr};
    use crate::ppc::exec::{ExecOutcome, XER_SO, cr_field, execute};
    use crate::ppc::insn::Insn;
    use crate::ppc::mpc750;
    use crate::ppc::state::Ppc32State;

    use super::HID0_DCE;

    struct RamBus {
        mem: Vec<u8>,
    }

    impl RamBus {
        fn new(size: usize) -> Self {
            Self { mem: vec![0; size] }
        }
    }

    impl MemoryBus for RamBus {
        fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8> {
            self.mem
                .get(addr.as_u32() as usize)
                .copied()
                .ok_or(BusFault::Unmapped)
        }
        fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get(off..off + 2).ok_or(BusFault::Unmapped)?;
            Ok(u16::from_be_bytes([s[0], s[1]]))
        }
        fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get(off..off + 4).ok_or(BusFault::Unmapped)?;
            Ok(u32::from_be_bytes([s[0], s[1], s[2], s[3]]))
        }
        fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get(off..off + 8).ok_or(BusFault::Unmapped)?;
            Ok(u64::from_be_bytes([
                s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
            ]))
        }
        fn write_u8(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
            let slot = self
                .mem
                .get_mut(addr.as_u32() as usize)
                .ok_or(BusFault::Unmapped)?;
            *slot = val;
            Ok(())
        }
        fn write_u16(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get_mut(off..off + 2).ok_or(BusFault::Unmapped)?;
            s.copy_from_slice(&val.to_be_bytes());
            Ok(())
        }
        fn write_u32(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get_mut(off..off + 4).ok_or(BusFault::Unmapped)?;
            s.copy_from_slice(&val.to_be_bytes());
            Ok(())
        }
        fn write_u64(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get_mut(off..off + 8).ok_or(BusFault::Unmapped)?;
            s.copy_from_slice(&val.to_be_bytes());
            Ok(())
        }
    }

    fn enc_d(opcd: u32, reg: u32, ra: u32, d: i16) -> Insn {
        Insn((opcd << 26) | (reg << 21) | (ra << 16) | u32::from(d as u16))
    }

    fn enc_x31(reg: u32, ra: u32, rb: u32, xo10: u32, rc: bool) -> Insn {
        Insn((31 << 26) | (reg << 21) | (ra << 16) | (rb << 11) | (xo10 << 1) | u32::from(rc))
    }

    #[test]
    fn scalar_loads_stores_misaligned_byte_reverse_and_update_precision() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = RamBus::new(0x1000);

        // stwu r3, 0x20(r1) stores big-endian word and updates r1.
        state.gpr[1] = 0x100;
        state.gpr[3] = 0x1234_80AB;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(37, 3, 1, 0x20),
            &mut bus,
        );
        assert_eq!(state.gpr[1], 0x120);
        assert_eq!(&bus.mem[0x120..0x124], &[0x12, 0x34, 0x80, 0xAB]);

        // lbz, lhz, lha (sign-extended negative halfword 0x80AB -> 0xFFFF_80AB).
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(34, 4, 1, 3),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(40, 5, 1, 2),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(42, 6, 1, 2),
            &mut bus,
        );
        assert_eq!(state.gpr[4], 0xAB);
        assert_eq!(state.gpr[5], 0x0000_80AB);
        assert_eq!(state.gpr[6], 0xFFFF_80AB);

        // Misaligned stw + lwz across odd address 0x121.
        state.gpr[7] = 0xDEAD_BEEF;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(36, 7, 1, 1),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(32, 8, 1, 1),
            &mut bus,
        );
        assert_eq!(state.gpr[8], 0xDEAD_BEEF);

        // Byte-reverse: stwbrx / lwbrx / sthbrx / lhbrx.
        state.gpr[9] = 0x200;
        state.gpr[10] = 4;
        state.gpr[11] = 0x1122_3344;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(11, 9, 10, 662, false),
            &mut bus,
        );
        assert_eq!(&bus.mem[0x204..0x208], &[0x44, 0x33, 0x22, 0x11]);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(12, 9, 10, 534, false),
            &mut bus,
        );
        assert_eq!(state.gpr[12], 0x1122_3344);

        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(11, 9, 10, 918, false),
            &mut bus,
        );
        assert_eq!(&bus.mem[0x204..0x206], &[0x44, 0x33]);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(13, 9, 10, 790, false),
            &mut bus,
        );
        assert_eq!(state.gpr[13], 0x0000_3344);

        // Update-form fault leaves rA untouched for precise restart.
        state.gpr[14] = 0x8000_0000; // unmapped on 4 KB RamBus
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x50,
            enc_d(33, 15, 14, 4),
            &mut bus,
        );
        assert!(matches!(
            out,
            ExecOutcome::Exception {
                resume_pc: 0x50,
                ..
            }
        ));
        assert_eq!(state.gpr[14], 0x8000_0000);
    }

    #[test]
    fn multiple_and_string_loads_stores_and_alignment() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = RamBus::new(0x1000);

        // stmw r29..r31 then lmw back into r29..r31.
        state.gpr[1] = 0x300;
        state.gpr[29] = 0xAAAA_0029;
        state.gpr[30] = 0xBBBB_0030;
        state.gpr[31] = 0xCCCC_0031;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(47, 29, 1, 0),
            &mut bus,
        );
        state.gpr[29] = 0;
        state.gpr[30] = 0;
        state.gpr[31] = 0;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(46, 29, 1, 0),
            &mut bus,
        );
        assert_eq!(state.gpr[29], 0xAAAA_0029);
        assert_eq!(state.gpr[30], 0xBBBB_0030);
        assert_eq!(state.gpr[31], 0xCCCC_0031);

        // Misaligned lmw raises Alignment with DSISR[15..=21] = 0b00_0_0111 (MPCFPE32B Table 6-15).
        let lmw_misaligned = enc_d(46, 29, 1, 2);
        let out = execute(&mut state, &mpc750::PROFILE, 0x80, lmw_misaligned, &mut bus);
        match out {
            ExecOutcome::Exception {
                exc: Exception::Alignment { dar, dsisr },
                resume_pc,
            } => {
                assert_eq!(resume_pc, 0x80);
                assert_eq!(dar, 0x302);
                assert_eq!((dsisr >> 10) & 0x7F, 0b000_0111);
            }
            other => panic!("expected Alignment, got {other:?}"),
        }

        // lswi with 6 bytes starting at r31 wraps to r0 and zero-fills low 2 bytes of r0.
        bus.mem[0x400..0x406].copy_from_slice(&[0x11, 0x22, 0x33, 0x44, 0x55, 0x66]);
        state.gpr[2] = 0x400;
        state.gpr[0] = 0xFFFF_FFFF;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(31, 2, 6, 597, false),
            &mut bus,
        );
        assert_eq!(state.gpr[31], 0x1122_3344);
        assert_eq!(state.gpr[0], 0x5566_0000);

        // stswx with XER=6 stores those 6 bytes to 0x410; XER=0 is a no-op.
        state.xer = 6;
        state.gpr[3] = 0x10;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(31, 2, 3, 661, false),
            &mut bus,
        );
        assert_eq!(
            &bus.mem[0x410..0x416],
            &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66]
        );

        state.xer = 0;
        state.gpr[2] = 0xFFFF_0000; // unmapped, must not be accessed when XER=0
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0,
                enc_x31(5, 2, 0, 533, false),
                &mut bus
            ),
            ExecOutcome::Next {
                cycles: 1,
                trace_suppressed: false,
            }
        );

        // lswi in LE mode raises Alignment.
        state.msr |= msr::LE;
        assert!(matches!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0,
                enc_x31(5, 2, 4, 597, false),
                &mut bus
            ),
            ExecOutcome::Exception {
                exc: Exception::Alignment { .. },
                ..
            }
        ));
    }

    #[test]
    fn lwarx_stwcx_reservation_success_and_invalidation() {
        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        let mut bus = RamBus::new(0x1000);
        bus.write_u32(PhysAddr::from_u32(0x200), 0x1234_5678)
            .unwrap();

        cpu.state_mut().gpr[3] = 0x200;
        cpu.state_mut().gpr[4] = 0;
        cpu.state_mut().gpr[5] = 0xCAFE_BABE;
        cpu.state_mut().xer = XER_SO;

        // 1. lwarx sets reservation and loads word.
        execute(
            cpu.state_mut(),
            &mpc750::PROFILE,
            0,
            enc_x31(6, 3, 4, 20, false),
            &mut bus,
        );
        assert_eq!(cpu.state().gpr[6], 0x1234_5678);
        assert_eq!(cpu.state().reservation, Some(0x200));

        // 2. stwcx. succeeds, writes memory, clears reservation, sets CR0 = EQ | SO.
        execute(
            cpu.state_mut(),
            &mpc750::PROFILE,
            0,
            enc_x31(5, 3, 4, 150, true),
            &mut bus,
        );
        assert_eq!(
            bus.read_u32(PhysAddr::from_u32(0x200)).unwrap(),
            0xCAFE_BABE
        );
        assert_eq!(cpu.state().reservation, None);
        assert_eq!(cr_field(cpu.state().cr, 0), 0b0011); // EQ | SO

        // 3. Second stwcx. without reservation fails, leaves memory unchanged, sets CR0 = SO only.
        cpu.state_mut().gpr[5] = 0xDEAD_0000;
        execute(
            cpu.state_mut(),
            &mpc750::PROFILE,
            0,
            enc_x31(5, 3, 4, 150, true),
            &mut bus,
        );
        assert_eq!(
            bus.read_u32(PhysAddr::from_u32(0x200)).unwrap(),
            0xCAFE_BABE
        );
        assert_eq!(cr_field(cpu.state().cr, 0), 0b0001); // SO only

        // 4. External cache-line snoop invalidation causes stwcx. to fail.
        execute(
            cpu.state_mut(),
            &mpc750::PROFILE,
            0,
            enc_x31(6, 3, 4, 20, false),
            &mut bus,
        );
        cpu.invalidate_reservation(PhysAddr::from_u32(0x21C)); // same 32-byte line
        execute(
            cpu.state_mut(),
            &mpc750::PROFILE,
            0,
            enc_x31(5, 3, 4, 150, true),
            &mut bus,
        );
        assert_eq!(
            bus.read_u32(PhysAddr::from_u32(0x200)).unwrap(),
            0xCAFE_BABE
        );
        assert_eq!(cr_field(cpu.state().cr, 0), 0b0001);
    }

    #[test]
    fn dcbz_clears_cache_line_and_traps_when_dce_clear_or_cache_inhibited() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = RamBus::new(0x1000);
        bus.mem[0x100..0x140].fill(0xAA);

        state.gpr[3] = 0x114; // inside 32-byte line 0x100..0x120
        let dcbz = enc_x31(0, 0, 3, 1014, false);

        // 1. HID0[DCE] = 0 -> Alignment with dcbz DSISR[15..=21] = 0b10_1_1111 (Table 6-15).
        match execute(&mut state, &mpc750::PROFILE, 0x40, dcbz, &mut bus) {
            ExecOutcome::Exception {
                exc: Exception::Alignment { dar, dsisr },
                resume_pc,
            } => {
                assert_eq!(resume_pc, 0x40);
                assert_eq!(dar, 0x114);
                assert_eq!((dsisr >> 10) & 0x7F, 0b101_1111);
            }
            other => panic!("expected Alignment, got {other:?}"),
        }

        // 2. Enable HID0[DCE] in real mode (W=0, I=0) -> zeroes 0x100..0x120 only.
        state.hid0 |= HID0_DCE;
        assert_eq!(
            execute(&mut state, &mpc750::PROFILE, 0x40, dcbz, &mut bus),
            ExecOutcome::Next {
                cycles: 1,
                trace_suppressed: false,
            }
        );
        assert!(bus.mem[0x100..0x120].iter().all(|&b| b == 0));
        assert!(bus.mem[0x120..0x140].iter().all(|&b| b == 0xAA));

        // 3. Cache-inhibited DBAT (I=1, bit 26 -> 0x20 in lower) -> Alignment exception.
        state.msr |= msr::DR;
        state.dbat[0].upper = 0x0000_0003; // EA 0x0000_0000, 128 KB, Vs=1, Vp=1
        state.dbat[0].lower = 0x0000_0022; // BRPN=0, I=1 (WIMG=0100), PP=RW
        assert!(matches!(
            execute(&mut state, &mpc750::PROFILE, 0x40, dcbz, &mut bus),
            ExecOutcome::Exception {
                exc: Exception::Alignment { dar: 0x114, .. },
                ..
            }
        ));
    }
}
