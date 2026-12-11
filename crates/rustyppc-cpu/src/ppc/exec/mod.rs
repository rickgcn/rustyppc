//! 32-bit `PowerPC` instruction execution dispatch and shared register/memory helpers.

mod branch;
mod fpu;
mod integer;
mod load_store;
mod system;

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::{BusFault, MemoryBus};

use crate::ppc::exception::{Exception, mcheck_srr1, program_srr1};
use crate::ppc::insn::Insn;
use crate::ppc::mmu::{AccessKind, TranslateError};
use crate::ppc::profile::Ppc32Profile;
use crate::ppc::state::Ppc32State;
use crate::ppc::tlb::SoftTlb;

/// `XER` summary overflow bit (`SO`, MSB-0 bit 0).
pub const XER_SO: u32 = 1 << 31;
/// `XER` overflow bit (`OV`, MSB-0 bit 1).
pub const XER_OV: u32 = 1 << 30;
/// `XER` carry bit (`CA`, MSB-0 bit 2).
pub const XER_CA: u32 = 1 << 29;

/// Outcome of executing a single decoded instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExecOutcome {
    /// Advance `PC` to `pc + 4` and retire normally.
    Next { cycles: u32, trace_suppressed: bool },
    /// Jump to `target_pc` (branch or `rfi`).
    Branch {
        target_pc: u32,
        cycles: u32,
        is_branch: bool,
        trace_suppressed: bool,
    },
    /// Raise a synchronous exception using `resume_pc` for `SRR0`.
    Exception { exc: Exception, resume_pc: u32 },
}

/// Dispatches and executes one 32-bit instruction word at `pc` using a fresh [`SoftTlb`].
pub fn execute<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
) -> ExecOutcome {
    let mut tlb = SoftTlb::new();
    let outcome = execute_with_tlb(state, profile, pc, insn, bus, &mut tlb);
    if let Err(fault) = tlb.flush_dcbz_line(bus) {
        return ExecOutcome::Exception {
            exc: bus_fault_to_exc(fault),
            resume_pc: pc,
        };
    }
    outcome
}

/// Dispatches and executes one 32-bit instruction word at `pc`, reusing `tlb` for translations
/// and applying TLB invalidation side effects for `tlbie`, `mtsr`/`mtsrin`, and MMU `mtspr`.
#[inline]
pub fn execute_with_tlb<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    match insn.opcd() {
        3 => system::exec_twi(state, pc, insn),
        7 => integer::exec_mulli(state, insn),
        8 => integer::exec_subfic(state, insn),
        10 => integer::exec_cmpli(state, insn),
        11 => integer::exec_cmpi(state, insn),
        12 => integer::exec_addic(state, insn, false),
        13 => integer::exec_addic(state, insn, true),
        14 => integer::exec_addi(state, insn, false),
        15 => integer::exec_addi(state, insn, true),
        16 => branch::exec_bc(state, pc, insn),
        17 => system::exec_sc(pc),
        18 => branch::exec_b(state, pc, insn),
        19 => match insn.xo10() {
            50 => system::exec_rfi(state, pc),
            150 => system::exec_isync(),
            _ => branch::exec_opcode_19(state, pc, insn),
        },
        20 => integer::exec_rlwimi(state, insn),
        21 => integer::exec_rlwinm(state, insn),
        23 => integer::exec_rlwnm(state, insn),
        24..=29 => integer::exec_logical_imm(state, insn),
        31 => dispatch_opcode_31(state, profile, pc, insn, bus, tlb),
        32..=45 => load_store::exec_scalar_d(state, profile, pc, insn, bus, tlb),
        46 => load_store::exec_lmw(state, profile, pc, insn, bus, tlb),
        47 => load_store::exec_stmw(state, profile, pc, insn, bus, tlb),
        48..=55 => fpu::exec_load_store_d(state, profile, pc, insn, bus, tlb),
        59 => fpu::exec_opcode_59(state, profile, pc, insn),
        63 => fpu::exec_opcode_63(state, profile, pc, insn),
        _ => illegal_insn(pc),
    }
}

/// Routes Opcode 31 extended opcodes directly to their owning module in a single jump table.
#[inline]
fn dispatch_opcode_31<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    let xo = insn.xo10();
    match xo {
        // Integer X-form and XO-form (with OE=0 and OE=1).
        0 | 8 | 10 | 11 | 24 | 26 | 28 | 32 | 40 | 60 | 75 | 104 | 124 | 136 | 138 | 200 | 202
        | 232 | 234 | 235 | 266 | 284 | 316 | 412 | 444 | 459 | 476 | 491 | 520 | 522 | 536
        | 552 | 616 | 648 | 650 | 712 | 714 | 744 | 746 | 747 | 778 | 792 | 824 | 922 | 954
        | 971 | 1003 => integer::exec_opcode_31(state, insn),

        // Indexed integer load/store, atomic, string, and dcbz.
        20 | 23 | 55 | 87 | 119 | 150 | 151 | 183 | 215 | 247 | 279 | 311 | 343 | 375 | 407
        | 439 | 533 | 534 | 597 | 661 | 662 | 725 | 790 | 918 | 1014 => {
            load_store::try_exec_opcode_31(state, profile, pc, insn, bus, tlb)
                .unwrap_or_else(|| illegal_insn(pc))
        }

        // System, SPR, SR, CR, trap, sync, and cache/TLB management.
        4 | 19 | 54 | 83 | 86 | 144 | 146 | 210 | 242 | 246 | 278 | 306 | 339 | 371 | 467 | 470
        | 512 | 566 | 595 | 598 | 659 | 854 | 982 => {
            system::exec_opcode_31(state, profile, pc, insn, bus, tlb)
        }

        // Indexed floating-point loads and stores.
        535 | 567 | 599 | 631 | 663 | 695 | 727 | 759 | 983 => {
            fpu::try_exec_opcode_31(state, profile, pc, insn, bus, tlb)
                .unwrap_or_else(|| illegal_insn(pc))
        }

        _ => illegal_insn(pc),
    }
}

#[inline]
const fn illegal_insn(pc: u32) -> ExecOutcome {
    ExecOutcome::Exception {
        exc: Exception::Program {
            srr1_flags: program_srr1::ILLEGAL,
        },
        resume_pc: pc,
    }
}

/// Reads CR field `field` (`0..=7`, MSB-0) as a 4-bit value (`LT|GT|EQ|SO`).
#[inline(always)]
pub const fn cr_field(cr: u32, field: u8) -> u32 {
    let shift = 28 - ((field as u32) * 4);
    (cr >> shift) & 0xF
}

/// Updates CR field `field` (`0..=7`, MSB-0) with a 4-bit value (`LT|GT|EQ|SO`).
#[inline(always)]
pub fn set_cr_field(state: &mut Ppc32State, field: u8, nib: u32) {
    let shift = 28 - (u32::from(field) * 4);
    state.cr = (state.cr & !(0xF << shift)) | ((nib & 0xF) << shift);
}

/// Updates `CR0` from signed integer `result` plus `XER[SO]` (`MPCFPE32B §2.1.3`).
#[inline(always)]
pub fn update_cr0(state: &mut Ppc32State, result: u32) {
    let signed = result as i32;
    let mut nib = if signed < 0 {
        0b1000
    } else if signed > 0 {
        0b0100
    } else {
        0b0010
    };
    if (state.xer & XER_SO) != 0 {
        nib |= 0b0001;
    }
    set_cr_field(state, 0, nib);
}

/// Reads CR bit `bit` (`0..=31`, MSB-0).
#[inline(always)]
pub const fn cr_bit(cr: u32, bit: u8) -> bool {
    (cr & (1u32 << (31 - bit))) != 0
}

/// Writes CR bit `bit` (`0..=31`, MSB-0).
#[inline(always)]
pub fn set_cr_bit(state: &mut Ppc32State, bit: u8, val: bool) {
    let mask = 1u32 << (31 - bit);
    if val {
        state.cr |= mask;
    } else {
        state.cr &= !mask;
    }
}

/// Updates `XER[OV]` and latches `XER[SO]` when `overflow` is set.
#[inline(always)]
pub fn set_xer_ov(state: &mut Ppc32State, overflow: bool) {
    if overflow {
        state.xer |= XER_OV | XER_SO;
    } else {
        state.xer &= !XER_OV;
    }
}

/// Sets or clears `XER[CA]`.
#[inline(always)]
pub fn set_xer_ca(state: &mut Ppc32State, carry: bool) {
    if carry {
        state.xer |= XER_CA;
    } else {
        state.xer &= !XER_CA;
    }
}

/// Encodes the architectural `DSISR` bits `15..=31` for an Alignment exception (`MPCFPE32B Table 6-14`).
pub const fn alignment_dsisr(insn: Insn) -> u32 {
    let w = insn.0;
    let reg_fields = (w >> 16) & 0x3FF; // bits 6..=15 -> DSISR[22..=31]
    if insn.opcd() == 31 {
        let b15_16 = ((w >> 1) & 0x3) << 15;
        let b17 = ((w >> 6) & 0x1) << 14;
        let b18_21 = ((w >> 7) & 0xF) << 10;
        b15_16 | b17 | b18_21 | reg_fields
    } else {
        let b17 = ((w >> 26) & 0x1) << 14;
        let b18_21 = ((w >> 27) & 0xF) << 10;
        b17 | b18_21 | reg_fields
    }
}

/// Translates `ea` for data load and reads a single byte from `bus`.
pub fn load_u8<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    bus: &mut B,
) -> Result<u8, Exception> {
    let tr = crate::ppc::mmu::translate(state, profile, ea, AccessKind::Load, bus)
        .map_err(translate_err_to_exc)?;
    bus.read_u8(tr.phys).map_err(bus_fault_to_exc)
}

/// Translates `ea` for data store and writes a single byte to `bus`.
pub fn store_u8<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    val: u8,
    bus: &mut B,
) -> Result<(), Exception> {
    let tr = crate::ppc::mmu::translate(state, profile, ea, AccessKind::Store, bus)
        .map_err(translate_err_to_exc)?;
    bus.write_u8(tr.phys, val).map_err(bus_fault_to_exc)
}

/// Translates `ea` for data load and reads a big-endian `u16`, splitting misaligned accesses.
pub fn load_u16<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    bus: &mut B,
) -> Result<u16, Exception> {
    if (ea & 1) == 0 {
        let tr = crate::ppc::mmu::translate(state, profile, ea, AccessKind::Load, bus)
            .map_err(translate_err_to_exc)?;
        return bus.read_u16(tr.phys).map_err(bus_fault_to_exc);
    }
    let b0 = load_u8(state, profile, ea, bus)?;
    let b1 = load_u8(state, profile, ea.wrapping_add(1), bus)?;
    Ok(u16::from_be_bytes([b0, b1]))
}

/// Translates `ea` for data store and writes a big-endian `u16`, validating all pages before
/// writing on misaligned accesses.
pub fn store_u16<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    val: u16,
    bus: &mut B,
) -> Result<(), Exception> {
    if (ea & 1) == 0 {
        let tr = crate::ppc::mmu::translate(state, profile, ea, AccessKind::Store, bus)
            .map_err(translate_err_to_exc)?;
        return bus.write_u16(tr.phys, val).map_err(bus_fault_to_exc);
    }
    let p0 = crate::ppc::mmu::translate(state, profile, ea, AccessKind::Store, bus)
        .map_err(translate_err_to_exc)?
        .phys;
    let p1 = crate::ppc::mmu::translate(state, profile, ea.wrapping_add(1), AccessKind::Store, bus)
        .map_err(translate_err_to_exc)?
        .phys;
    let bytes = val.to_be_bytes();
    bus.write_u8(p0, bytes[0]).map_err(bus_fault_to_exc)?;
    bus.write_u8(p1, bytes[1]).map_err(bus_fault_to_exc)
}

/// Translates `ea` for data load and reads a big-endian `u32`, splitting misaligned accesses.
pub fn load_u32<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    bus: &mut B,
) -> Result<u32, Exception> {
    if (ea & 3) == 0 {
        let tr = crate::ppc::mmu::translate(state, profile, ea, AccessKind::Load, bus)
            .map_err(translate_err_to_exc)?;
        return bus.read_u32(tr.phys).map_err(bus_fault_to_exc);
    }
    let mut bytes = [0u8; 4];
    for (i, slot) in bytes.iter_mut().enumerate() {
        *slot = load_u8(state, profile, ea.wrapping_add(i as u32), bus)?;
    }
    Ok(u32::from_be_bytes(bytes))
}

/// Translates `ea` for data store and writes a big-endian `u32`, validating all pages before
/// writing on misaligned accesses.
pub fn store_u32<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    val: u32,
    bus: &mut B,
) -> Result<(), Exception> {
    if (ea & 3) == 0 {
        let tr = crate::ppc::mmu::translate(state, profile, ea, AccessKind::Store, bus)
            .map_err(translate_err_to_exc)?;
        return bus.write_u32(tr.phys, val).map_err(bus_fault_to_exc);
    }
    let mut addrs = [PhysAddr::from_u32(0); 4];
    for (i, slot) in addrs.iter_mut().enumerate() {
        *slot = crate::ppc::mmu::translate(
            state,
            profile,
            ea.wrapping_add(i as u32),
            AccessKind::Store,
            bus,
        )
        .map_err(translate_err_to_exc)?
        .phys;
    }
    let bytes = val.to_be_bytes();
    for (pa, byte) in addrs.into_iter().zip(bytes) {
        bus.write_u8(pa, byte).map_err(bus_fault_to_exc)?;
    }
    Ok(())
}

/// Translates word-aligned `ea` for data load and reads a big-endian `u64`, splitting
/// 4-byte-aligned accesses that straddle an 8-byte boundary.
pub fn load_u64<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    bus: &mut B,
) -> Result<u64, Exception> {
    if (ea & 7) == 0 {
        let tr = crate::ppc::mmu::translate(state, profile, ea, AccessKind::Load, bus)
            .map_err(translate_err_to_exc)?;
        return bus.read_u64(tr.phys).map_err(bus_fault_to_exc);
    }
    let hi = load_u32(state, profile, ea, bus)?;
    let lo = load_u32(state, profile, ea.wrapping_add(4), bus)?;
    Ok((u64::from(hi) << 32) | u64::from(lo))
}

/// Translates word-aligned `ea` for data store and writes a big-endian `u64`, validating both
/// word translations before writing when `ea` is only 4-byte aligned.
pub fn store_u64<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    val: u64,
    bus: &mut B,
) -> Result<(), Exception> {
    if (ea & 7) == 0 {
        let tr = crate::ppc::mmu::translate(state, profile, ea, AccessKind::Store, bus)
            .map_err(translate_err_to_exc)?;
        return bus.write_u64(tr.phys, val).map_err(bus_fault_to_exc);
    }
    let p_hi = crate::ppc::mmu::translate(state, profile, ea, AccessKind::Store, bus)
        .map_err(translate_err_to_exc)?
        .phys;
    let p_lo =
        crate::ppc::mmu::translate(state, profile, ea.wrapping_add(4), AccessKind::Store, bus)
            .map_err(translate_err_to_exc)?
            .phys;
    bus.write_u32(p_hi, (val >> 32) as u32)
        .map_err(bus_fault_to_exc)?;
    bus.write_u32(p_lo, val as u32).map_err(bus_fault_to_exc)
}

/// Converts an MMU translation failure into the corresponding architectural exception.
pub const fn translate_err_to_exc(err: TranslateError) -> Exception {
    match err {
        TranslateError::Exception(exc) => exc,
        TranslateError::Bus(fault) => bus_fault_to_exc(fault),
    }
}

/// Converts a physical bus fault into a Machine Check (`TEA`) exception.
pub const fn bus_fault_to_exc(fault: BusFault) -> Exception {
    match fault {
        BusFault::TransferError | BusFault::Unmapped => Exception::MachineCheck {
            srr1_flags: mcheck_srr1::TEA,
        },
    }
}

#[inline(always)]
pub(crate) fn load_u8_tlb<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<u8, Exception> {
    let pa = tlb
        .translate_load(state, profile, ea, bus)
        .map_err(translate_err_to_exc)?;
    if tlb.has_pending_dcbz() {
        let mut b = [0u8; 1];
        if tlb.try_read_dcbz(pa.as_u32(), &mut b) {
            return Ok(b[0]);
        }
    }
    bus.read_u8(pa).map_err(bus_fault_to_exc)
}

#[inline(always)]
pub(crate) fn store_u8_tlb<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    val: u8,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<(), Exception> {
    let tr = tlb
        .translate_store(state, profile, ea, bus)
        .map_err(translate_err_to_exc)?;
    if tlb.has_pending_dcbz() {
        if tr.wimg.cache_inhibited() {
            tlb.flush_dcbz_line(bus).map_err(bus_fault_to_exc)?;
        } else if tlb.try_write_dcbz(tr.phys.as_u32(), &[val]) {
            return Ok(());
        }
    }
    bus.write_u8(tr.phys, val).map_err(bus_fault_to_exc)
}

#[inline(always)]
pub(crate) fn load_u16_tlb<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<u16, Exception> {
    if (ea & 1) == 0 {
        let pa = tlb
            .translate_load(state, profile, ea, bus)
            .map_err(translate_err_to_exc)?;
        if tlb.has_pending_dcbz() {
            let mut b = [0u8; 2];
            if tlb.try_read_dcbz(pa.as_u32(), &mut b) {
                return Ok(u16::from_be_bytes(b));
            }
        }
        return bus.read_u16(pa).map_err(bus_fault_to_exc);
    }
    load_u16_misaligned(state, profile, ea, bus, tlb)
}

#[cold]
#[inline(never)]
fn load_u16_misaligned<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<u16, Exception> {
    let b0 = load_u8_tlb(state, profile, ea, bus, tlb)?;
    let b1 = load_u8_tlb(state, profile, ea.wrapping_add(1), bus, tlb)?;
    Ok(u16::from_be_bytes([b0, b1]))
}

#[inline(always)]
pub(crate) fn store_u16_tlb<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    val: u16,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<(), Exception> {
    if (ea & 1) == 0 {
        let tr = tlb
            .translate_store(state, profile, ea, bus)
            .map_err(translate_err_to_exc)?;
        if tlb.has_pending_dcbz() {
            if tr.wimg.cache_inhibited() {
                tlb.flush_dcbz_line(bus).map_err(bus_fault_to_exc)?;
            } else if tlb.try_write_dcbz(tr.phys.as_u32(), &val.to_be_bytes()) {
                return Ok(());
            }
        }
        return bus.write_u16(tr.phys, val).map_err(bus_fault_to_exc);
    }
    store_u16_misaligned(state, profile, ea, val, bus, tlb)
}

#[cold]
#[inline(never)]
fn store_u16_misaligned<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    val: u16,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<(), Exception> {
    let p0 = tlb
        .translate_store(state, profile, ea, bus)
        .map_err(translate_err_to_exc)?
        .phys;
    let p1 = tlb
        .translate_store(state, profile, ea.wrapping_add(1), bus)
        .map_err(translate_err_to_exc)?
        .phys;
    let bytes = val.to_be_bytes();
    if !(tlb.has_pending_dcbz() && tlb.try_write_dcbz(p0.as_u32(), &[bytes[0]])) {
        bus.write_u8(p0, bytes[0]).map_err(bus_fault_to_exc)?;
    }
    if !(tlb.has_pending_dcbz() && tlb.try_write_dcbz(p1.as_u32(), &[bytes[1]])) {
        bus.write_u8(p1, bytes[1]).map_err(bus_fault_to_exc)?;
    }
    Ok(())
}

#[inline(always)]
pub(crate) fn load_u32_tlb<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<u32, Exception> {
    if (ea & 3) == 0 {
        let pa = tlb
            .translate_load(state, profile, ea, bus)
            .map_err(translate_err_to_exc)?;
        if tlb.has_pending_dcbz() {
            let mut b = [0u8; 4];
            if tlb.try_read_dcbz(pa.as_u32(), &mut b) {
                return Ok(u32::from_be_bytes(b));
            }
        }
        return bus.read_u32(pa).map_err(bus_fault_to_exc);
    }
    load_u32_misaligned(state, profile, ea, bus, tlb)
}

#[cold]
#[inline(never)]
fn load_u32_misaligned<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<u32, Exception> {
    let mut bytes = [0u8; 4];
    for (i, slot) in bytes.iter_mut().enumerate() {
        *slot = load_u8_tlb(state, profile, ea.wrapping_add(i as u32), bus, tlb)?;
    }
    Ok(u32::from_be_bytes(bytes))
}

#[inline(always)]
pub(crate) fn store_u32_tlb<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    val: u32,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<(), Exception> {
    if (ea & 3) == 0 {
        let tr = tlb
            .translate_store(state, profile, ea, bus)
            .map_err(translate_err_to_exc)?;
        if tlb.has_pending_dcbz() {
            if tr.wimg.cache_inhibited() {
                tlb.flush_dcbz_line(bus).map_err(bus_fault_to_exc)?;
            } else if tlb.try_write_dcbz(tr.phys.as_u32(), &val.to_be_bytes()) {
                return Ok(());
            }
        }
        return bus.write_u32(tr.phys, val).map_err(bus_fault_to_exc);
    }
    store_u32_misaligned(state, profile, ea, val, bus, tlb)
}

#[cold]
#[inline(never)]
fn store_u32_misaligned<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    val: u32,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<(), Exception> {
    let mut addrs = [PhysAddr::from_u32(0); 4];
    for (i, slot) in addrs.iter_mut().enumerate() {
        *slot = tlb
            .translate_store(state, profile, ea.wrapping_add(i as u32), bus)
            .map_err(translate_err_to_exc)?
            .phys;
    }
    let bytes = val.to_be_bytes();
    for (pa, byte) in addrs.into_iter().zip(bytes) {
        if !(tlb.has_pending_dcbz() && tlb.try_write_dcbz(pa.as_u32(), &[byte])) {
            bus.write_u8(pa, byte).map_err(bus_fault_to_exc)?;
        }
    }
    Ok(())
}

#[inline(always)]
pub(crate) fn load_u64_tlb<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<u64, Exception> {
    if (ea & 7) == 0 {
        let pa = tlb
            .translate_load(state, profile, ea, bus)
            .map_err(translate_err_to_exc)?;
        if tlb.has_pending_dcbz() {
            let mut b = [0u8; 8];
            if tlb.try_read_dcbz(pa.as_u32(), &mut b) {
                return Ok(u64::from_be_bytes(b));
            }
        }
        return bus.read_u64(pa).map_err(bus_fault_to_exc);
    }
    let hi = load_u32_tlb(state, profile, ea, bus, tlb)?;
    let lo = load_u32_tlb(state, profile, ea.wrapping_add(4), bus, tlb)?;
    Ok((u64::from(hi) << 32) | u64::from(lo))
}

#[inline(always)]
pub(crate) fn store_u64_tlb<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    val: u64,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Result<(), Exception> {
    if (ea & 7) == 0 {
        let tr = tlb
            .translate_store(state, profile, ea, bus)
            .map_err(translate_err_to_exc)?;
        if tlb.has_pending_dcbz() {
            if tr.wimg.cache_inhibited() {
                tlb.flush_dcbz_line(bus).map_err(bus_fault_to_exc)?;
            } else if tlb.try_write_dcbz(tr.phys.as_u32(), &val.to_be_bytes()) {
                return Ok(());
            }
        }
        return bus.write_u64(tr.phys, val).map_err(bus_fault_to_exc);
    }
    let p_hi = tlb
        .translate_store(state, profile, ea, bus)
        .map_err(translate_err_to_exc)?
        .phys;
    let p_lo = tlb
        .translate_store(state, profile, ea.wrapping_add(4), bus)
        .map_err(translate_err_to_exc)?
        .phys;
    let hi = (val >> 32) as u32;
    let lo = val as u32;
    if !(tlb.has_pending_dcbz() && tlb.try_write_dcbz(p_hi.as_u32(), &hi.to_be_bytes())) {
        bus.write_u32(p_hi, hi).map_err(bus_fault_to_exc)?;
    }
    if !(tlb.has_pending_dcbz() && tlb.try_write_dcbz(p_lo.as_u32(), &lo.to_be_bytes())) {
        bus.write_u32(p_lo, lo).map_err(bus_fault_to_exc)?;
    }
    Ok(())
}
