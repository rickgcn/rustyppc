//! `extern "C"` slow-path trampolines invoked from compiled Cranelift blocks.
//!
//! All slow-path helpers preserve exact reference-interpreter semantics (MMU translation,
//! alignment/DSI/Program exceptions, `dcbz` line buffering, MMIO timing synchronization, and
//! self-modifying-code page invalidation).

use rustyppc_cpu::cpu::StepStatus;
use rustyppc_cpu::ppc::exception::{Exception, msr};
use rustyppc_cpu::ppc::exec::{
    ExecOutcome, alignment_dsisr, bus_fault_to_exc, execute_with_tlb, load_u8, load_u16, load_u32,
    store_u8, store_u16, store_u32, translate_err_to_exc,
};
use rustyppc_cpu::ppc::insn::Insn;
use rustyppc_cpu::ppc::mmu::{self, AccessKind};

use crate::context::{BlockExit, JitBus, JitContext, JitEnv, LoadKind, StoreKind};

type PhysRange = (u32, u32);
type StoreWriteRanges = (PhysRange, Option<PhysRange>);

#[inline]
fn load_u64_exact<B: JitBus>(
    env: &mut JitEnv<'_, B>,
    ea: u32,
    insn: Insn,
    insn_pc: u32,
) -> Result<u64, Exception> {
    if (ea & 3) != 0 {
        let _ = insn_pc;
        return Err(Exception::Alignment {
            dar: ea,
            dsisr: alignment_dsisr(insn),
        });
    }
    let profile = env.core.profile();
    let (state, tlb) = env.core.jit_state_and_tlb_mut();
    if (ea & 7) == 0 {
        let pa = tlb
            .translate_load(state, profile, ea, env.bus)
            .map_err(translate_err_to_exc)?;
        if tlb.has_pending_dcbz() {
            let mut b = [0u8; 8];
            if tlb.try_read_dcbz(pa.as_u32(), &mut b) {
                return Ok(u64::from_be_bytes(b));
            }
        }
        return env.bus.read_u64(pa).map_err(bus_fault_to_exc);
    }
    let hi = load_u32_with_tlb(state, profile, ea, env.bus, tlb)?;
    let lo = load_u32_with_tlb(state, profile, ea.wrapping_add(4), env.bus, tlb)?;
    Ok((u64::from(hi) << 32) | u64::from(lo))
}

#[inline]
fn store_u64_exact<B: JitBus>(
    env: &mut JitEnv<'_, B>,
    ea: u32,
    val: u64,
    insn: Insn,
) -> Result<StoreWriteRanges, Exception> {
    if (ea & 3) != 0 {
        return Err(Exception::Alignment {
            dar: ea,
            dsisr: alignment_dsisr(insn),
        });
    }
    let profile = env.core.profile();
    let (state, tlb) = env.core.jit_state_and_tlb_mut();
    if (ea & 7) == 0 {
        let tr = tlb
            .translate_store(state, profile, ea, env.bus)
            .map_err(translate_err_to_exc)?;
        let pa = tr.phys.as_u32();
        if tlb.has_pending_dcbz() {
            if tr.wimg.cache_inhibited() {
                tlb.flush_dcbz_line(env.bus).map_err(bus_fault_to_exc)?;
            } else if tlb.try_write_dcbz(pa, &val.to_be_bytes()) {
                return Ok(((pa, 8), None));
            }
        }
        env.bus.write_u64(tr.phys, val).map_err(bus_fault_to_exc)?;
        return Ok(((pa, 8), None));
    }
    let tr0 = tlb
        .translate_store(state, profile, ea, env.bus)
        .map_err(translate_err_to_exc)?;
    let tr1 = tlb
        .translate_store(state, profile, ea.wrapping_add(4), env.bus)
        .map_err(translate_err_to_exc)?;
    let p0 = tr0.phys.as_u32();
    let p1 = tr1.phys.as_u32();
    let hi = (val >> 32) as u32;
    let lo = val as u32;
    store_u32_phys(tlb, tr0, hi, env.bus)?;
    store_u32_phys(tlb, tr1, lo, env.bus)?;
    Ok(((p0, 4), Some((p1, 4))))
}

#[inline]
fn load_u32_with_tlb<B: JitBus>(
    state: &rustyppc_cpu::ppc::state::Ppc32State,
    profile: &rustyppc_cpu::ppc::profile::Ppc32Profile,
    ea: u32,
    bus: &mut B,
    tlb: &mut rustyppc_cpu::ppc::tlb::SoftTlb,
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
    load_u32(state, profile, ea, bus)
}

#[inline]
fn store_u32_phys<B: JitBus>(
    tlb: &mut rustyppc_cpu::ppc::tlb::SoftTlb,
    tr: mmu::Translation,
    val: u32,
    bus: &mut B,
) -> Result<(), Exception> {
    if tlb.has_pending_dcbz() {
        if tr.wimg.cache_inhibited() {
            tlb.flush_dcbz_line(bus).map_err(bus_fault_to_exc)?;
        } else if tlb.try_write_dcbz(tr.phys.as_u32(), &val.to_be_bytes()) {
            return Ok(());
        }
    }
    bus.write_u32(tr.phys, val).map_err(bus_fault_to_exc)
}

#[inline]
fn page_line_mask(start_pa: u32, end_pa: u32) -> u64 {
    if end_pa <= start_pa {
        return 0;
    }
    let first_line = (start_pa & 0x0FFF) >> 6;
    let last_line = ((end_pa - 1) & 0x0FFF) >> 6;
    let count = (last_line - first_line) + 1;
    let span = if count >= 64 {
        u64::MAX
    } else {
        (1u64 << count) - 1
    };
    span << first_line
}

#[inline]
fn is_code_range(ctx: &JitContext, start_pa: u32, byte_len: u32) -> bool {
    if byte_len == 0 {
        return false;
    }
    let end_pa = start_pa.saturating_add(byte_len);
    let first_page = start_pa >> 12;
    let last_page = (end_pa - 1) >> 12;
    for page in first_page..=last_page {
        let word_idx = u64::from(page);
        if word_idx >= ctx.code_bitmap_words {
            continue;
        }
        let page_base = page << 12;
        let seg_start = start_pa.max(page_base);
        let seg_end = end_pa.min(page_base.saturating_add(4096));
        // SAFETY: `code_bitmap_ptr` points to `code_bitmap_words` valid `u64` words owned by
        // `BlockCache` for the duration of the compiled block invocation.
        let word = unsafe { *ctx.code_bitmap_ptr.add(word_idx as usize) };
        if (word & page_line_mask(seg_start, seg_end)) != 0 {
            return true;
        }
    }
    false
}

#[inline]
fn record_written_range<B: JitBus>(
    ctx: &JitContext,
    env: &mut JitEnv<'_, B>,
    start_pa: u32,
    byte_len: u32,
) -> bool {
    if is_code_range(ctx, start_pa, byte_len) {
        env.invalidated_ranges.push((start_pa, byte_len));
        // Always force an immediate exit when a store hits an active 64-byte code line so
        // `Ppc32Jit` unlinks and invalidates any modified block before a direct chain can jump to it.
        return true;
    }
    false
}

/// Slow-path memory load helper called from JIT code on TLB miss, MMIO, unaligned access, active
/// `dcbz` line, or `DABR` watchpoint.
///
/// # Safety
///
/// `ctx` must point to an initialized [`JitContext`] whose `env` points to a live [`JitEnv`] for
/// `B` exclusively borrowed for the duration of this call.
pub unsafe extern "C" fn helper_load<B: JitBus>(
    ctx: *mut JitContext,
    ea: u32,
    kind: u32,
    insn_pc: u32,
    insn_word: u32,
    insn_idx: u32,
) -> u64 {
    // SAFETY: `ctx` and `ctx.env` are valid exclusive references for the lifetime of the call.
    let ctx_ref = unsafe { &mut *ctx };
    let env = unsafe { &mut *(ctx_ref.env.cast::<JitEnv<'_, B>>()) };

    env.bus
        .sync_jit_cycles(u64::from(ctx_ref.retired_insns) + u64::from(insn_idx));

    let res: Result<u64, Exception> = match kind {
        x if x == LoadKind::U8 as u32 => {
            let profile = env.core.profile();
            let (state, tlb) = env.core.jit_state_and_tlb_mut();
            tlb.translate_load(state, profile, ea, env.bus)
                .map_err(translate_err_to_exc)
                .and_then(|pa| {
                    if tlb.has_pending_dcbz() {
                        let mut b = [0u8; 1];
                        if tlb.try_read_dcbz(pa.as_u32(), &mut b) {
                            return Ok(u64::from(b[0]));
                        }
                    }
                    env.bus.read_u8(pa).map(u64::from).map_err(bus_fault_to_exc)
                })
        }
        x if x == LoadKind::U16 as u32
            || x == LoadKind::I16SignExt as u32
            || x == LoadKind::U16ByteRev as u32 =>
        {
            let profile = env.core.profile();
            let (state, tlb) = env.core.jit_state_and_tlb_mut();
            let raw = if (ea & 1) == 0 {
                tlb.translate_load(state, profile, ea, env.bus)
                    .map_err(translate_err_to_exc)
                    .and_then(|pa| {
                        if tlb.has_pending_dcbz() {
                            let mut b = [0u8; 2];
                            if tlb.try_read_dcbz(pa.as_u32(), &mut b) {
                                return Ok(u16::from_be_bytes(b));
                            }
                        }
                        env.bus.read_u16(pa).map_err(bus_fault_to_exc)
                    })
            } else if tlb.has_pending_dcbz() {
                let b0 = tlb
                    .translate_load(state, profile, ea, env.bus)
                    .map_err(translate_err_to_exc)
                    .and_then(|pa| {
                        let mut b = [0u8; 1];
                        if tlb.try_read_dcbz(pa.as_u32(), &mut b) {
                            Ok(b[0])
                        } else {
                            env.bus.read_u8(pa).map_err(bus_fault_to_exc)
                        }
                    });
                b0.and_then(|v0| {
                    tlb.translate_load(state, profile, ea.wrapping_add(1), env.bus)
                        .map_err(translate_err_to_exc)
                        .and_then(|pa| {
                            let mut b = [0u8; 1];
                            let v1 = if tlb.try_read_dcbz(pa.as_u32(), &mut b) {
                                b[0]
                            } else {
                                env.bus.read_u8(pa).map_err(bus_fault_to_exc)?
                            };
                            Ok(u16::from_be_bytes([v0, v1]))
                        })
                })
            } else {
                load_u16(state, profile, ea, env.bus)
            };
            raw.map(|v| {
                if kind == LoadKind::I16SignExt as u32 {
                    u64::from(i32::from(v as i16) as u32)
                } else if kind == LoadKind::U16ByteRev as u32 {
                    u64::from(v.swap_bytes())
                } else {
                    u64::from(v)
                }
            })
        }
        x if x == LoadKind::U32 as u32 || x == LoadKind::U32ByteRev as u32 => {
            let profile = env.core.profile();
            let (state, tlb) = env.core.jit_state_and_tlb_mut();
            let raw = if (ea & 3) == 0 {
                load_u32_with_tlb(state, profile, ea, env.bus, tlb)
            } else if tlb.has_pending_dcbz() {
                let mut bytes = [0u8; 4];
                let mut err = None;
                for (i, slot) in bytes.iter_mut().enumerate() {
                    match tlb
                        .translate_load(state, profile, ea.wrapping_add(i as u32), env.bus)
                        .map_err(translate_err_to_exc)
                        .and_then(|pa| {
                            let mut b = [0u8; 1];
                            if tlb.try_read_dcbz(pa.as_u32(), &mut b) {
                                Ok(b[0])
                            } else {
                                env.bus.read_u8(pa).map_err(bus_fault_to_exc)
                            }
                        }) {
                        Ok(b) => *slot = b,
                        Err(e) => {
                            err = Some(e);
                            break;
                        }
                    }
                }
                match err {
                    Some(e) => Err(e),
                    None => Ok(u32::from_be_bytes(bytes)),
                }
            } else {
                load_u32(state, profile, ea, env.bus)
            };
            raw.map(|v| {
                if kind == LoadKind::U32ByteRev as u32 {
                    u64::from(v.swap_bytes())
                } else {
                    u64::from(v)
                }
            })
        }
        x if x == LoadKind::F64 as u32 => load_u64_exact(env, ea, Insn(insn_word), insn_pc),
        _ => {
            let profile = env.core.profile();
            let (state, _) = env.core.jit_state_and_tlb_mut();
            load_u8(state, profile, ea, env.bus).map(u64::from)
        }
    };

    match res {
        Ok(val) => {
            if env.bus.jit_mmio_touched() {
                let (state, _) = env.core.jit_state_and_tlb_mut();
                state.pc = insn_pc.wrapping_add(4);
                state.cycles = state.cycles.wrapping_add(u64::from(insn_idx) + 1);
                ctx_ref.retired_insns = ctx_ref.retired_insns.wrapping_add(insn_idx + 1);
                ctx_ref.budget_rem = ctx_ref.budget_rem.saturating_sub(insn_idx + 1);
                ctx_ref.last_chain_slot = core::ptr::null_mut();
                ctx_ref.exit_code = BlockExit::EarlyExit as u32;
            } else {
                ctx_ref.exit_code = BlockExit::Normal as u32;
            }
            val
        }
        Err(exc) => {
            {
                let (state, _) = env.core.jit_state_and_tlb_mut();
                state.cycles = state.cycles.wrapping_add(u64::from(insn_idx));
                state.reservation =
                    (ctx_ref.reservation_pa != u32::MAX).then_some(ctx_ref.reservation_pa);
            }
            let status = env.core.deliver_exception(exc, insn_pc);
            ctx_ref.reservation_pa = env.core.state().reservation.unwrap_or(u32::MAX);
            ctx_ref.last_chain_slot = core::ptr::null_mut();
            match status {
                StepStatus::Checkstop => {
                    ctx_ref.retired_insns = ctx_ref.retired_insns.wrapping_add(insn_idx);
                    ctx_ref.budget_rem = ctx_ref.budget_rem.saturating_sub(insn_idx);
                    ctx_ref.exit_code = BlockExit::Checkstop as u32;
                }
                _ => {
                    ctx_ref.retired_insns = ctx_ref.retired_insns.wrapping_add(insn_idx + 1);
                    ctx_ref.budget_rem = ctx_ref.budget_rem.saturating_sub(insn_idx + 1);
                    ctx_ref.exit_code = BlockExit::Exception as u32;
                }
            }
            0
        }
    }
}

/// Slow-path memory store helper called from JIT code on TLB miss, MMIO, unaligned access, active
/// `dcbz` line, `DABR` watchpoint, or writes to compiled code pages.
///
/// # Safety
///
/// `ctx` must point to an initialized [`JitContext`] whose `env` points to a live [`JitEnv`] for
/// `B` exclusively borrowed for the duration of this call.
pub unsafe extern "C" fn helper_store<B: JitBus>(
    ctx: *mut JitContext,
    ea: u32,
    val: u64,
    kind: u32,
    insn_pc: u32,
    insn_word: u32,
    insn_idx: u32,
) -> u32 {
    // SAFETY: `ctx` and `ctx.env` are valid exclusive references for the lifetime of the call.
    let ctx_ref = unsafe { &mut *ctx };
    let env = unsafe { &mut *(ctx_ref.env.cast::<JitEnv<'_, B>>()) };

    env.bus
        .sync_jit_cycles(u64::from(ctx_ref.retired_insns) + u64::from(insn_idx));

    let res: Result<StoreWriteRanges, Exception> = match kind {
        x if x == StoreKind::U8 as u32 => {
            let profile = env.core.profile();
            let (state, tlb) = env.core.jit_state_and_tlb_mut();
            tlb.translate_store(state, profile, ea, env.bus)
                .map_err(translate_err_to_exc)
                .and_then(|tr| {
                    let pa = tr.phys.as_u32();
                    if tlb.has_pending_dcbz() {
                        if tr.wimg.cache_inhibited() {
                            tlb.flush_dcbz_line(env.bus).map_err(bus_fault_to_exc)?;
                        } else if tlb.try_write_dcbz(pa, &[val as u8]) {
                            return Ok(((pa, 1), None));
                        }
                    }
                    env.bus
                        .write_u8(tr.phys, val as u8)
                        .map_err(bus_fault_to_exc)?;
                    Ok(((pa, 1), None))
                })
        }
        x if x == StoreKind::U16 as u32 || x == StoreKind::U16ByteRev as u32 => {
            let v16 = if kind == StoreKind::U16ByteRev as u32 {
                (val as u16).swap_bytes()
            } else {
                val as u16
            };
            let profile = env.core.profile();
            let (state, tlb) = env.core.jit_state_and_tlb_mut();
            if (ea & 1) == 0 {
                tlb.translate_store(state, profile, ea, env.bus)
                    .map_err(translate_err_to_exc)
                    .and_then(|tr| {
                        let pa = tr.phys.as_u32();
                        if tlb.has_pending_dcbz() {
                            if tr.wimg.cache_inhibited() {
                                tlb.flush_dcbz_line(env.bus).map_err(bus_fault_to_exc)?;
                            } else if tlb.try_write_dcbz(pa, &v16.to_be_bytes()) {
                                return Ok(((pa, 2), None));
                            }
                        }
                        env.bus.write_u16(tr.phys, v16).map_err(bus_fault_to_exc)?;
                        Ok(((pa, 2), None))
                    })
            } else {
                let tr0 = tlb
                    .translate_store(state, profile, ea, env.bus)
                    .map_err(translate_err_to_exc);
                let tr1 = tr0.and_then(|t0| {
                    tlb.translate_store(state, profile, ea.wrapping_add(1), env.bus)
                        .map_err(translate_err_to_exc)
                        .map(|t1| (t0, t1))
                });
                tr1.and_then(|(t0, t1)| {
                    if tlb.has_pending_dcbz() {
                        tlb.flush_dcbz_line(env.bus).map_err(bus_fault_to_exc)?;
                    }
                    store_u16(state, profile, ea, v16, env.bus)?;
                    Ok(((t0.phys.as_u32(), 1), Some((t1.phys.as_u32(), 1))))
                })
            }
        }
        x if x == StoreKind::U32 as u32 || x == StoreKind::U32ByteRev as u32 => {
            let v32 = if kind == StoreKind::U32ByteRev as u32 {
                (val as u32).swap_bytes()
            } else {
                val as u32
            };
            let profile = env.core.profile();
            let (state, tlb) = env.core.jit_state_and_tlb_mut();
            if (ea & 3) == 0 {
                tlb.translate_store(state, profile, ea, env.bus)
                    .map_err(translate_err_to_exc)
                    .and_then(|tr| {
                        let pa = tr.phys.as_u32();
                        store_u32_phys(tlb, tr, v32, env.bus)?;
                        Ok(((pa, 4), None))
                    })
            } else {
                let tr0 = tlb
                    .translate_store(state, profile, ea, env.bus)
                    .map_err(translate_err_to_exc);
                let tr1 = tr0.and_then(|t0| {
                    tlb.translate_store(state, profile, ea.wrapping_add(3), env.bus)
                        .map_err(translate_err_to_exc)
                        .map(|t1| (t0, t1))
                });
                tr1.and_then(|(t0, t1)| {
                    if tlb.has_pending_dcbz() {
                        tlb.flush_dcbz_line(env.bus).map_err(bus_fault_to_exc)?;
                    }
                    store_u32(state, profile, ea, v32, env.bus)?;
                    let p0 = t0.phys.as_u32();
                    let p1 = t1.phys.as_u32();
                    if (p0 >> 12) == (p1 >> 12) {
                        Ok(((p0, 4), None))
                    } else {
                        let len0 = 4096 - (p0 & 0x0FFF);
                        let len1 = 4u32.saturating_sub(len0);
                        Ok(((p0, len0), Some((p1 & !0x0FFF, len1))))
                    }
                })
            }
        }
        x if x == StoreKind::F64 as u32 => store_u64_exact(env, ea, val, Insn(insn_word)),
        _ => {
            let profile = env.core.profile();
            let (state, _) = env.core.jit_state_and_tlb_mut();
            store_u8(state, profile, ea, val as u8, env.bus).map(|()| ((0, 0), None))
        }
    };

    match res {
        Ok(((pa0, len0), second)) => {
            let mut smc_self = record_written_range(ctx_ref, env, pa0, len0);
            if let Some((pa1, len1)) = second {
                smc_self |= record_written_range(ctx_ref, env, pa1, len1);
            }
            if smc_self || env.bus.jit_mmio_touched() {
                let (state, _) = env.core.jit_state_and_tlb_mut();
                state.pc = insn_pc.wrapping_add(4);
                state.cycles = state.cycles.wrapping_add(u64::from(insn_idx) + 1);
                ctx_ref.retired_insns = ctx_ref.retired_insns.wrapping_add(insn_idx + 1);
                ctx_ref.budget_rem = ctx_ref.budget_rem.saturating_sub(insn_idx + 1);
                ctx_ref.last_chain_slot = core::ptr::null_mut();
                ctx_ref.exit_code = BlockExit::EarlyExit as u32;
                BlockExit::EarlyExit as u32
            } else {
                ctx_ref.exit_code = BlockExit::Normal as u32;
                BlockExit::Normal as u32
            }
        }
        Err(exc) => {
            {
                let (state, _) = env.core.jit_state_and_tlb_mut();
                state.cycles = state.cycles.wrapping_add(u64::from(insn_idx));
                state.reservation =
                    (ctx_ref.reservation_pa != u32::MAX).then_some(ctx_ref.reservation_pa);
            }
            let status = env.core.deliver_exception(exc, insn_pc);
            ctx_ref.reservation_pa = env.core.state().reservation.unwrap_or(u32::MAX);
            ctx_ref.last_chain_slot = core::ptr::null_mut();
            match status {
                StepStatus::Checkstop => {
                    ctx_ref.retired_insns = ctx_ref.retired_insns.wrapping_add(insn_idx);
                    ctx_ref.budget_rem = ctx_ref.budget_rem.saturating_sub(insn_idx);
                    ctx_ref.exit_code = BlockExit::Checkstop as u32;
                    BlockExit::Checkstop as u32
                }
                _ => {
                    ctx_ref.retired_insns = ctx_ref.retired_insns.wrapping_add(insn_idx + 1);
                    ctx_ref.budget_rem = ctx_ref.budget_rem.saturating_sub(insn_idx + 1);
                    ctx_ref.exit_code = BlockExit::Exception as u32;
                    BlockExit::Exception as u32
                }
            }
        }
    }
}

/// Terminal fallback trampoline executing one instruction via the reference interpreter.
///
/// Always ends the active JIT block (`EarlyExit`, `Exception`, or `Checkstop`) so `step_batch`
/// can synchronize `TB`/`DEC`, MMIO deadlines, and any `icbi`/`dcbz`/`stmw` code invalidations.
///
/// # Safety
///
/// `ctx` must point to an initialized [`JitContext`] whose `env` points to a live [`JitEnv`] for
/// `B` exclusively borrowed for the duration of this call.
pub unsafe extern "C" fn helper_fallback<B: JitBus>(
    ctx: *mut JitContext,
    insn_pc: u32,
    insn_word: u32,
    insn_idx: u32,
) -> u32 {
    // SAFETY: `ctx` and `ctx.env` are valid exclusive references for the lifetime of the call.
    let ctx_ref = unsafe { &mut *ctx };
    let env = unsafe { &mut *(ctx_ref.env.cast::<JitEnv<'_, B>>()) };

    env.bus
        .sync_jit_cycles(u64::from(ctx_ref.retired_insns) + u64::from(insn_idx));

    let insn = Insn(insn_word);
    // Capture `icbi` or fallback-store EA before execution (handles update-form `stfsu`/`stfsux`).
    let is_icbi = insn.opcd() == 31 && insn.xo10() == 982;
    let store_len: u32 = match insn.opcd() {
        47 => 128,    // stmw (up to 32 words)
        52 | 53 => 4, // stfs / stfsu
        31 => match insn.xo10() {
            150 | 663 | 695 | 983 => 4, // stwcx. / stfsx / stfsux / stfiwx
            661 | 725 => 128,           // stswx / stswi
            1014 => 32,                 // dcbz
            _ => 0,
        },
        _ => 0,
    };
    let pre_ea = if is_icbi || store_len > 0 {
        let state = env.core.state();
        let ea = if matches!(insn.opcd(), 47 | 52 | 53) {
            let base = if insn.ra() == 0 {
                0
            } else {
                state.gpr[insn.ra()]
            };
            base.wrapping_add(insn.simm() as u32)
        } else if insn.opcd() == 31 && insn.xo10() == 725 {
            if insn.ra() == 0 {
                0
            } else {
                state.gpr[insn.ra()]
            }
        } else {
            let base = if insn.ra() == 0 {
                0
            } else {
                state.gpr[insn.ra()]
            };
            base.wrapping_add(state.gpr[insn.rb()])
        };
        Some(ea)
    } else {
        None
    };

    let old_msr = env.core.state().msr;
    let profile = env.core.profile();
    let outcome = {
        let (state, tlb) = env.core.jit_state_and_tlb_mut();
        state.reservation = (ctx_ref.reservation_pa != u32::MAX).then_some(ctx_ref.reservation_pa);
        let res = execute_with_tlb(state, profile, insn_pc, insn, env.bus, tlb);
        ctx_ref.reservation_pa = state.reservation.unwrap_or(u32::MAX);
        res
    };

    if is_icbi && let Some(ea) = pre_ea {
        // Per PowerPC PEM, `icbi` uses data address translation (`MSR[DR]`, load semantics) to
        // invalidate a single 32-byte cache block.
        let state = env.core.state();
        let pa_opt = if (state.msr & msr::DR) == 0 {
            Some(ea)
        } else {
            mmu::translate_readonly(state, profile, ea, AccessKind::Load, env.bus)
                .or_else(|_| {
                    mmu::translate_readonly(state, profile, ea, AccessKind::Fetch, env.bus)
                })
                .ok()
                .map(|tr| tr.phys.as_u32())
        };
        if let Some(pa) = pa_opt {
            let line_pa = pa & !31;
            if is_code_range(ctx_ref, line_pa, 32) {
                env.invalidated_ranges.push((line_pa, 32));
            }
        }
    } else if store_len > 0
        && let Some(ea) = pre_ea
    {
        let state = env.core.state();
        let start_ea = if insn.opcd() == 31 && insn.xo10() == 1014 {
            ea & !31
        } else {
            ea
        };
        let end_ea = start_ea.wrapping_add(store_len);
        let first_page = start_ea >> 12;
        let last_page = end_ea.wrapping_sub(1) >> 12;
        let page_count = last_page.wrapping_sub(first_page).min(1) + 1;
        for p in 0..page_count {
            let seg_ea = if p == 0 {
                start_ea
            } else {
                (first_page.wrapping_add(p)) << 12
            };
            let page_end = (seg_ea & !0x0FFF).wrapping_add(4096);
            let seg_len = store_len.min(page_end.wrapping_sub(seg_ea));
            if let Ok(tr) =
                mmu::translate_readonly(state, profile, seg_ea, AccessKind::Store, env.bus)
            {
                let pa = tr.phys.as_u32();
                if is_code_range(ctx_ref, pa, seg_len) {
                    env.invalidated_ranges.push((pa, seg_len));
                }
            }
        }
    }

    ctx_ref.last_chain_slot = core::ptr::null_mut();
    let new_msr = env.core.state().msr;
    let mtmsr_safe_continue = insn.opcd() == 31
        && insn.xo10() == 146
        && ((old_msr & msr::EE) != 0 || (new_msr & msr::EE) == 0)
        && (new_msr & (msr::POW | msr::SE | msr::BE)) == 0;
    let can_continue_budget = !env.bus.jit_mmio_touched()
        && env.invalidated_ranges.is_empty()
        && (mtmsr_safe_continue
            || matches!(insn.opcd(), 46 | 47 | 48..=53 | 59 | 63)
            || (insn.opcd() == 31
                && matches!(
                    insn.xo10(),
                    20 | 54
                        | 86
                        | 150
                        | 246
                        | 278
                        | 470
                        | 533
                        | 535
                        | 567
                        | 597
                        | 598
                        | 661
                        | 663
                        | 695
                        | 725
                        | 982
                        | 983
                        | 1014
                )));
    let ok_exit = if can_continue_budget {
        BlockExit::Normal as u32
    } else {
        BlockExit::EarlyExit as u32
    };
    match outcome {
        ExecOutcome::Next { cycles, .. } => {
            let (state, _) = env.core.jit_state_and_tlb_mut();
            state.pc = insn_pc.wrapping_add(4);
            state.cycles = state
                .cycles
                .wrapping_add(u64::from(insn_idx) + u64::from(cycles));
            ctx_ref.retired_insns = ctx_ref.retired_insns.wrapping_add(insn_idx + 1);
            ctx_ref.budget_rem = ctx_ref.budget_rem.saturating_sub(insn_idx + 1);
            ctx_ref.exit_code = ok_exit;
            ok_exit
        }
        ExecOutcome::Branch {
            target_pc, cycles, ..
        } => {
            let (state, _) = env.core.jit_state_and_tlb_mut();
            state.pc = target_pc;
            state.cycles = state
                .cycles
                .wrapping_add(u64::from(insn_idx) + u64::from(cycles));
            ctx_ref.retired_insns = ctx_ref.retired_insns.wrapping_add(insn_idx + 1);
            ctx_ref.budget_rem = ctx_ref.budget_rem.saturating_sub(insn_idx + 1);
            ctx_ref.exit_code = ok_exit;
            ok_exit
        }
        ExecOutcome::Exception { exc, resume_pc } => {
            {
                let (state, _) = env.core.jit_state_and_tlb_mut();
                state.cycles = state.cycles.wrapping_add(u64::from(insn_idx));
            }
            let status = env.core.deliver_exception(exc, resume_pc);
            ctx_ref.reservation_pa = env.core.state().reservation.unwrap_or(u32::MAX);
            match status {
                StepStatus::Checkstop => {
                    ctx_ref.retired_insns = ctx_ref.retired_insns.wrapping_add(insn_idx);
                    ctx_ref.budget_rem = ctx_ref.budget_rem.saturating_sub(insn_idx);
                    ctx_ref.exit_code = BlockExit::Checkstop as u32;
                    BlockExit::Checkstop as u32
                }
                _ => {
                    ctx_ref.retired_insns = ctx_ref.retired_insns.wrapping_add(insn_idx + 1);
                    ctx_ref.budget_rem = ctx_ref.budget_rem.saturating_sub(insn_idx + 1);
                    ctx_ref.exit_code = BlockExit::Exception as u32;
                    BlockExit::Exception as u32
                }
            }
        }
    }
}
