//! Top-level 32-bit `PowerPC` Cranelift JIT execution engine with direct block chaining.

use core::ffi::c_void;

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::irq::InterruptController;
use rustyppc_cpu::cpu::StepStatus;
use rustyppc_cpu::ppc::Ppc32Cpu;

use crate::cache::{BlockCache, DEFAULT_COMPILE_THRESHOLD};
use crate::compiler::BlockCompiler;
use crate::context::{
    BlockExit, BlockKey, ChainSlot, GuestMemoryView, JitBus, JitContext, JitEnv, MAX_BLOCK_INSNS,
};
use crate::helpers::{helper_fallback, helper_load, helper_store};

/// Outcome of executing one or more JIT blocks via [`Ppc32Jit::step_block`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JitStepOutcome {
    pub steps_retired: u32,
    pub cycles_retired: u64,
    pub last_status: StepStatus,
    pub mmio_touched: bool,
}

/// Per-core Cranelift block JIT execution engine backed by [`BlockCache`].
pub struct Ppc32Jit {
    cache: BlockCache,
    invalidated_ranges_scratch: Vec<(u32, u32)>,
}

impl Ppc32Jit {
    /// Initializes a JIT engine for a guest with `ram_bytes` bytes of contiguous physical RAM
    /// using the default hot-block compilation threshold.
    pub fn new(ram_bytes: usize) -> Result<Self, String> {
        Self::with_compile_threshold(ram_bytes, DEFAULT_COMPILE_THRESHOLD)
    }

    /// Initializes a JIT engine that compiles a basic block once visited `compile_threshold` times.
    ///
    /// Pass `1` in differential tests to compile every block on its very first visit.
    pub fn with_compile_threshold(
        ram_bytes: usize,
        compile_threshold: u16,
    ) -> Result<Self, String> {
        Ok(Self {
            cache: BlockCache::new(ram_bytes, compile_threshold)?,
            invalidated_ranges_scratch: Vec::with_capacity(16),
        })
    }

    /// Invalidates all compiled blocks residing in the 4 KiB physical RAM page `page`.
    #[inline]
    pub fn invalidate_code_page(&mut self, page: u32) {
        self.cache.invalidate_page(page);
    }

    /// Clears all compiled code blocks and frees executable memory (used on hard reset / snapshot load).
    pub fn flush_all(&mut self) {
        let _ = self.cache.flush_all();
    }

    pub const fn compile_count(&self) -> u64 {
        self.cache.compile_count()
    }

    pub const fn invalidation_count(&self) -> u64 {
        self.cache.invalidation_count()
    }

    pub const fn chain_patch_count(&self) -> u64 {
        self.cache.chain_patch_count()
    }

    /// Executes up to `budget` guest instructions (at least 1 step) using directly chained native
    /// basic blocks, returning immediately on budget exhaustion, MMIO side effects, `TB`/`DEC`
    /// reads, exceptions, low-power idle, or Checkstop.
    pub fn step_block<B: JitBus, I: InterruptController + ?Sized>(
        &mut self,
        core: &mut Ppc32Cpu,
        bus: &mut B,
        irq: &I,
        budget: u32,
        mem: GuestMemoryView<'_>,
    ) -> JitStepOutcome {
        let ram_ptr = mem.ram.as_ptr().cast::<u8>().cast_mut();
        let ram_len = mem.ram.len() as u64;
        let rom_ptr = mem.rom.as_ptr();
        let rom_len = mem.rom.len() as u64;
        let rom_phys_base = mem.rom_phys_base;
        // SAFETY: `mem.ram` is a slice of `AtomicU8` (`UnsafeCell<u8>`) exclusively accessed on
        // the VM's single deterministic execution thread during this call, and `mem.rom` is an
        // immutable byte slice valid for the duration of this call.
        unsafe {
            self.step_block_raw(
                core,
                bus,
                irq,
                budget,
                ram_ptr,
                ram_len,
                rom_ptr,
                rom_len,
                rom_phys_base,
            )
        }
    }

    /// Raw-pointer inner entry point for [`Self::step_block`].
    ///
    /// # Safety
    ///
    /// `ram_ptr` must be valid for reads and writes of `ram_len` bytes for the entire duration of
    /// this call with no concurrent access from other threads. `rom_ptr` (when non-null) must be
    /// valid for reads of `rom_len` bytes mapped at `rom_phys_base..rom_phys_base + rom_len`.
    #[allow(clippy::too_many_arguments)]
    pub unsafe fn step_block_raw<B: JitBus, I: InterruptController + ?Sized>(
        &mut self,
        core: &mut Ppc32Cpu,
        bus: &mut B,
        irq: &I,
        budget: u32,
        ram_ptr: *mut u8,
        ram_len: u64,
        rom_ptr: *const u8,
        rom_len: u64,
        rom_phys_base: u32,
    ) -> JitStepOutcome {
        if budget == 0 || core.needs_interpreter_step(irq) {
            return Self::step_interpreter_one(core, bus, irq);
        }

        let (tb_base_cycles, tb_div, tb_offset) = match bus.jit_timebase_clock() {
            Some((base_cycles, div)) if div > 0 => {
                let base_tick = base_cycles / div;
                (base_cycles, div, core.state().tb.wrapping_sub(base_tick))
            }
            _ => (0, 0, 0),
        };

        let mut total_steps = 0u32;
        let mut budget_rem = budget;
        let mut last_status = StepStatus::Idle;
        let mut any_mmio = false;

        let mut pending_slot: *mut ChainSlot = core::ptr::null_mut();
        let mut pending_slot_epoch = 0u64;
        let mut pending_src_flags = 0u16;

        'dispatch: while budget_rem > 0 {
            if core.needs_interpreter_step(irq) {
                if total_steps > 0 {
                    break;
                }
                return Self::step_interpreter_one(core, bus, irq);
            }

            let pc = core.state().pc;
            let fetch_pa = match core.translate_fetch_phys(pc, bus) {
                Ok(pa) => pa.as_u32(),
                Err(exc) => {
                    if total_steps > 0 {
                        break;
                    }
                    let status = core.deliver_exception(exc, pc);
                    let (steps, cycles) = match status {
                        StepStatus::Retired { cycles } => (1, u64::from(cycles)),
                        StepStatus::Checkstop | StepStatus::Idle => (0, 0),
                    };
                    return JitStepOutcome {
                        steps_retired: steps,
                        cycles_retired: cycles,
                        last_status: status,
                        mmio_touched: bus.jit_mmio_touched(),
                    };
                }
            };

            let key = BlockKey::from_state(fetch_pa, core.state());
            let compiled = match self.cache.get(key) {
                Some(blk) => blk,
                None => {
                    if !self.cache.record_miss_and_should_compile(key) {
                        // Execute the entire cold basic block inline without probing `hot[]` on
                        // interior PCs (prevents hotness-table thrash and overlapping suffix blocks).
                        pending_slot = core::ptr::null_mut();
                        let entry_page = pc & !0x0FFF;
                        let phys_page = fetch_pa & !0x0FFF;
                        let mut cold_steps = 0u32;

                        while budget_rem > 0 && cold_steps < MAX_BLOCK_INSNS as u32 {
                            let cur_pc = core.state().pc;
                            if cold_steps > 0
                                && ((cur_pc & !0x0FFF) != entry_page
                                    || core.needs_interpreter_step(irq))
                            {
                                break;
                            }
                            let cur_pa = phys_page | (cur_pc & 0x0FFF);
                            let word_opt = unsafe {
                                Self::fetch_word_fast(
                                    cur_pa,
                                    ram_ptr,
                                    ram_len,
                                    rom_ptr,
                                    rom_len,
                                    rom_phys_base,
                                )
                            };
                            let needs_batch_sync = word_opt.is_none_or(|w| {
                                let op = w >> 26;
                                let xo = (w >> 1) & 0x3FF;
                                op == 17
                                    || (op == 19 && xo == 50)
                                    || (op == 31
                                        && (matches!(xo, 146 | 210 | 242 | 306 | 371 | 467)
                                            || (xo == 339
                                                && matches!(
                                                    rustyppc_cpu::ppc::spr::decode_spr_field(
                                                        (w >> 11) & 0x3FF,
                                                    ),
                                                    22 | 268 | 269
                                                ))))
                            });
                            if needs_batch_sync {
                                if total_steps > 0 {
                                    break 'dispatch;
                                }
                                return Self::step_interpreter_one(core, bus, irq);
                            }
                            if total_steps > 0 {
                                bus.sync_jit_cycles(u64::from(total_steps));
                            }
                            let pre_store_range =
                                word_opt.and_then(|w| Self::cold_store_target_pa(core, bus, w));
                            let st = core.step(bus, irq);
                            if let Some((pa, len)) = pre_store_range {
                                self.cache.invalidate_range(pa, len);
                            }
                            let mmio = bus.jit_mmio_touched();
                            any_mmio |= mmio;
                            match st {
                                StepStatus::Retired { .. } => {
                                    total_steps = total_steps.saturating_add(1);
                                    budget_rem = budget_rem.saturating_sub(1);
                                    cold_steps += 1;
                                    last_status = StepStatus::Retired {
                                        cycles: total_steps.max(1),
                                    };
                                    if mmio {
                                        break 'dispatch;
                                    }
                                    let is_term = word_opt.is_some_and(|w| {
                                        let op = w >> 26;
                                        let xo = (w >> 1) & 0x3FF;
                                        op == 16
                                            || op == 18
                                            || (op == 19 && (xo == 16 || xo == 528))
                                    });
                                    if is_term || core.state().pc != cur_pc.wrapping_add(4) {
                                        break;
                                    }
                                }
                                StepStatus::Idle => {
                                    last_status = StepStatus::Idle;
                                    break 'dispatch;
                                }
                                StepStatus::Checkstop => {
                                    last_status = StepStatus::Checkstop;
                                    break 'dispatch;
                                }
                            }
                        }
                        continue 'dispatch;
                    }
                    let is_ram = u64::from(fetch_pa) < ram_len;
                    let words = BlockCompiler::scan_block(key, |pa| {
                        // SAFETY: Caller guarantees `ram_ptr`/`ram_len` and `rom_ptr`/`rom_len` validity.
                        unsafe {
                            Self::fetch_word_fast(
                                pa,
                                ram_ptr,
                                ram_len,
                                rom_ptr,
                                rom_len,
                                rom_phys_base,
                            )
                        }
                        .or_else(|| bus.read_u32(PhysAddr::from_u32(pa)).ok())
                    });
                    if words.is_empty() {
                        // Leading instruction is `mftb`/`mftbu`/`mfdec` or bus fault: break so the
                        // board syncs `TB`/`DEC` before stepping it with the reference interpreter.
                        if total_steps > 0 {
                            break;
                        }
                        return Self::step_interpreter_one(core, bus, irq);
                    }
                    match self.cache.compile_and_insert(key, &words, is_ram) {
                        Ok(blk) => blk,
                        Err(_) => {
                            if total_steps > 0 {
                                break;
                            }
                            return Self::step_interpreter_one(core, bus, irq);
                        }
                    }
                }
            };

            // Patch the previous block's unchained exit edge to jump directly into `compiled`.
            if !pending_slot.is_null()
                && self.cache.arena_epoch() == pending_slot_epoch
                && key.flags == pending_src_flags
            {
                // SAFETY: `arena_epoch` matches, so `pending_slot` is still pinned in `slot_arena`.
                unsafe {
                    self.cache.patch_chain(pending_slot, key, compiled);
                }
            }

            // Never overshoot an upcoming device deadline, DEC expiry, or caller step budget.
            if budget_rem < compiled.max_insns {
                if total_steps > 0 {
                    break;
                }
                return Self::step_interpreter_one(core, bus, irq);
            }

            self.invalidated_ranges_scratch.clear();
            let (code_bitmap_ptr, code_bitmap_words) = self.cache.code_bitmap_raw();
            let enter = self.cache.enter_trampoline();
            let cur_block_start = fetch_pa;
            let cur_block_end = fetch_pa.saturating_add(compiled.max_insns * 4);

            let (mmio_touched, exit, new_total_retired, new_budget, exit_slot) = {
                let init_res_pa = core.state().reservation.unwrap_or(u32::MAX);
                let granule_mask = !(u32::from(core.profile().cache_line_size) - 1);
                let mut env = JitEnv {
                    core,
                    bus,
                    invalidated_ranges: &mut self.invalidated_ranges_scratch,
                };
                let (state_ptr, tlb_ptr) = {
                    let (st, tlb) = env.core.jit_state_and_tlb_mut();
                    (st as *mut _, tlb as *mut _)
                };

                let mut ctx = JitContext {
                    state: state_ptr,
                    tlb: tlb_ptr,
                    ram_ptr,
                    ram_len,
                    code_bitmap_ptr,
                    code_bitmap_words,
                    cur_block_start,
                    cur_block_end,
                    exit_code: BlockExit::Normal as u32,
                    retired_insns: total_steps,
                    budget_rem,
                    reservation_pa: init_res_pa,
                    granule_mask,
                    last_chain_slot: core::ptr::null_mut(),
                    tb_base_cycles,
                    tb_div,
                    tb_offset,
                    env: (&mut env as *mut JitEnv<'_, B>).cast::<c_void>(),
                    helper_load: helper_load::<B>,
                    helper_store: helper_store::<B>,
                    helper_fallback: helper_fallback::<B>,
                };

                // SAFETY: `enter` and `compiled.entry` were produced by `self.cache` with matching
                // `JitContext` ABI; `ctx` exclusively borrows `env`, `state`, `tlb`, `ram_ptr`,
                // and `code_bitmap_ptr` for the duration of this call.
                unsafe {
                    enter(compiled.entry, &mut ctx);
                }

                env.core.jit_state_and_tlb_mut().0.reservation =
                    (ctx.reservation_pa != u32::MAX).then_some(ctx.reservation_pa);

                (
                    env.bus.jit_mmio_touched(),
                    BlockExit::from_u32(ctx.exit_code),
                    ctx.retired_insns,
                    ctx.budget_rem,
                    ctx.last_chain_slot,
                )
            };

            if !self.invalidated_ranges_scratch.is_empty() {
                for i in 0..self.invalidated_ranges_scratch.len() {
                    let (start_pa, byte_len) = self.invalidated_ranges_scratch[i];
                    self.cache.invalidate_range(start_pa, byte_len);
                }
                self.invalidated_ranges_scratch.clear();
            }

            total_steps = new_total_retired;
            budget_rem = new_budget;
            any_mmio |= mmio_touched;

            match exit {
                BlockExit::Checkstop => {
                    last_status = StepStatus::Checkstop;
                    break;
                }
                BlockExit::EarlyExit | BlockExit::Exception => {
                    last_status = StepStatus::Retired {
                        cycles: total_steps.max(1),
                    };
                    break;
                }
                BlockExit::Normal => {
                    last_status = StepStatus::Retired {
                        cycles: total_steps.max(1),
                    };
                    if mmio_touched {
                        break;
                    }
                    pending_slot = exit_slot;
                    pending_slot_epoch = self.cache.arena_epoch();
                    pending_src_flags = key.flags;
                }
            }
        }

        JitStepOutcome {
            steps_retired: total_steps,
            cycles_retired: u64::from(total_steps),
            last_status,
            mmio_touched: any_mmio,
        }
    }

    #[inline]
    fn step_interpreter_one<B: JitBus, I: InterruptController + ?Sized>(
        core: &mut Ppc32Cpu,
        bus: &mut B,
        irq: &I,
    ) -> JitStepOutcome {
        let status = core.step(bus, irq);
        let (steps, cycles) = match status {
            StepStatus::Retired { cycles } => (1, u64::from(cycles)),
            StepStatus::Idle => (0, 0),
            StepStatus::Checkstop => (0, 0),
        };
        JitStepOutcome {
            steps_retired: steps,
            cycles_retired: cycles,
            last_status: status,
            mmio_touched: bus.jit_mmio_touched(),
        }
    }

    /// Returns `(phys_addr, byte_len)` if `word` is a store or `icbi` instruction so cold
    /// interpreter steps stay 100% SMC-coherent with compiled RAM blocks.
    #[inline]
    fn cold_store_target_pa<B: JitBus>(
        core: &Ppc32Cpu,
        bus: &mut B,
        word: u32,
    ) -> Option<(u32, u32)> {
        let op = word >> 26;
        let (is_d_form, byte_len, is_icbi) = match op {
            36 | 37 | 52 | 53 => (true, 4u32, false),
            38 | 39 => (true, 1, false),
            44 | 45 => (true, 2, false),
            47 => (true, 128, false),
            54 | 55 => (true, 8, false),
            31 => match (word >> 1) & 0x3FF {
                150 | 151 | 183 | 662 | 663 | 695 | 983 => (false, 4, false),
                215 | 247 => (false, 1, false),
                407 | 439 | 918 => (false, 2, false),
                727 | 759 => (false, 8, false),
                661 | 725 => (false, 128, false),
                1014 => (false, 32, false),
                982 => (false, 32, true),
                _ => return None,
            },
            _ => return None,
        };
        let st = core.state();
        let ra = ((word >> 16) & 0x1F) as usize;
        let base = if ra == 0 { 0 } else { st.gpr[ra] };
        let mut ea = if is_d_form {
            base.wrapping_add((word as i16 as i32) as u32)
        } else if op == 31 && ((word >> 1) & 0x3FF) == 725 {
            base
        } else {
            let rb = ((word >> 11) & 0x1F) as usize;
            base.wrapping_add(st.gpr[rb])
        };
        if byte_len == 32 {
            ea &= !31;
        }
        let kind = if is_icbi {
            rustyppc_cpu::ppc::mmu::AccessKind::Load
        } else {
            rustyppc_cpu::ppc::mmu::AccessKind::Store
        };
        let tr =
            rustyppc_cpu::ppc::mmu::translate_readonly(st, core.profile(), ea, kind, bus).ok()?;
        Some((tr.phys.as_u32(), byte_len))
    }

    #[inline(always)]
    unsafe fn fetch_word_fast(
        pa: u32,
        ram_ptr: *const u8,
        ram_len: u64,
        rom_ptr: *const u8,
        rom_len: u64,
        rom_phys_base: u32,
    ) -> Option<u32> {
        let pa64 = u64::from(pa);
        if pa64 + 4 <= ram_len {
            // SAFETY: Caller guarantees `ram_ptr` is valid for `ram_len` bytes.
            let raw = unsafe { (ram_ptr.add(pa as usize).cast::<u32>()).read_unaligned() };
            return Some(u32::from_be(raw));
        }
        if !rom_ptr.is_null() && rom_len > 0 && pa >= rom_phys_base {
            let off = u64::from(pa - rom_phys_base);
            if off + 4 <= rom_len {
                // SAFETY: Caller guarantees `rom_ptr` is valid for `rom_len` bytes.
                let raw = unsafe { (rom_ptr.add(off as usize).cast::<u32>()).read_unaligned() };
                return Some(u32::from_be(raw));
            }
        }
        None
    }
}
