//! C-ABI execution context, block cache keys, and bus integration traits for the JIT backend.

use core::ffi::c_void;
use core::sync::atomic::AtomicU8;

use rustyppc_core::bus::MemoryBus;
use rustyppc_cpu::ppc::Ppc32Cpu;
use rustyppc_cpu::ppc::exception::msr;
use rustyppc_cpu::ppc::state::Ppc32State;
use rustyppc_cpu::ppc::tlb::SoftTlb;

/// Maximum number of guest instructions compiled into a single basic block.
pub const MAX_BLOCK_INSNS: usize = 32;

/// Exit status written into [`JitContext::exit_code`] when a compiled block returns.
#[repr(u32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlockExit {
    /// Block ran to its static end or branch target; `retired_insns` instructions retired.
    Normal = 0,
    /// Slow-path helper finished an instruction that forces an immediate block exit (such as MMIO,
    /// same-page self-modifying code, or a terminal fallback instruction).
    EarlyExit = 1,
    /// Slow-path helper delivered a synchronous exception (`retired_insns` includes the trap).
    Exception = 2,
    /// Slow-path helper entered Checkstop (`retired_insns` excludes the trapped instruction).
    Checkstop = 3,
}

impl BlockExit {
    #[inline(always)]
    pub const fn from_u32(raw: u32) -> Self {
        match raw {
            0 => Self::Normal,
            1 => Self::EarlyExit,
            2 => Self::Exception,
            _ => Self::Checkstop,
        }
    }
}

/// Slow-path load operation kind passed to [`JitContext::helper_load`].
#[repr(u32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadKind {
    U8 = 0,
    U16 = 1,
    I16SignExt = 2,
    U32 = 3,
    U16ByteRev = 4,
    U32ByteRev = 5,
    F64 = 6,
}

impl LoadKind {
    #[inline(always)]
    pub const fn byte_size(self) -> u32 {
        match self {
            Self::U8 => 1,
            Self::U16 | Self::I16SignExt | Self::U16ByteRev => 2,
            Self::U32 | Self::U32ByteRev => 4,
            Self::F64 => 8,
        }
    }
}

/// Slow-path store operation kind passed to [`JitContext::helper_store`].
#[repr(u32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StoreKind {
    U8 = 0,
    U16 = 1,
    U32 = 2,
    U16ByteRev = 3,
    U32ByteRev = 4,
    F64 = 5,
}

impl StoreKind {
    #[inline(always)]
    pub const fn byte_size(self) -> u32 {
        match self {
            Self::U8 => 1,
            Self::U16 | Self::U16ByteRev => 2,
            Self::U32 | Self::U32ByteRev => 4,
            Self::F64 => 8,
        }
    }
}

/// Bitmask of CPU execution flags embedded in [`BlockKey`] that affect static IR generation.
pub mod ctx_flags {
    /// `MSR[IR]` (instruction address translation enabled).
    pub const IR: u16 = 1 << 0;
    /// `MSR[DR]` (data address translation enabled).
    pub const DR: u16 = 1 << 1;
    /// `MSR[PR]` (user privilege mode).
    pub const PR: u16 = 1 << 2;
    /// `MSR[FP]` (floating-point unit available).
    pub const FP: u16 = 1 << 3;
    /// `MSR[LE]` (little-endian mode).
    pub const LE: u16 = 1 << 4;
    /// `DABR[DR|DW]` enabled (forces loads/stores through the slow path for exact watchpoints).
    pub const DABR_ACTIVE: u16 = 1 << 5;
}

/// Cache key identifying a compiled basic block by its physical entry address and execution mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BlockKey {
    pub phys_pc: u32,
    pub flags: u16,
}

impl BlockKey {
    /// Extracts the static execution context key from `state` at `phys_pc`.
    #[inline(always)]
    pub const fn from_state(phys_pc: u32, state: &Ppc32State) -> Self {
        let m = state.msr;
        let mut flags = 0u16;
        if (m & msr::IR) != 0 {
            flags |= ctx_flags::IR;
        }
        if (m & msr::DR) != 0 {
            flags |= ctx_flags::DR;
        }
        if (m & msr::PR) != 0 {
            flags |= ctx_flags::PR;
        }
        if (m & msr::FP) != 0 {
            flags |= ctx_flags::FP;
        }
        if (m & msr::LE) != 0 {
            flags |= ctx_flags::LE;
        }
        if (state.dabr & 0b11) != 0 {
            flags |= ctx_flags::DABR_ACTIVE;
        }
        Self { phys_pc, flags }
    }
}

/// Safe view of contiguous guest physical RAM (`&[AtomicU8]`) and optional ROM (`&[u8]`)
/// supplied to [`crate::engine::Ppc32Jit::step_block`].
#[derive(Clone, Copy)]
pub struct GuestMemoryView<'a> {
    pub ram: &'a [AtomicU8],
    pub rom: &'a [u8],
    pub rom_phys_base: u32,
}

/// Extension of [`MemoryBus`] allowing boards to synchronize virtual time and report MMIO side
/// effects during JIT slow-path accesses.
pub trait JitBus: MemoryBus {
    /// Synchronizes board virtual time to account for `pending_cycles` already executed in the
    /// active JIT block before servicing a slow-path bus access.
    #[inline]
    fn sync_jit_cycles(&mut self, _pending_cycles: u64) {}

    /// Returns `true` if a slow-path access touched an MMIO device that requires immediate
    /// post-access scheduling (interrupts, power requests, or deadline refresh).
    #[inline]
    fn jit_mmio_touched(&self) -> bool {
        false
    }

    /// Returns `(base_cpu_cycles, tb_div)` describing how the board derives `Timebase` ticks from
    /// CPU cycles (`tb_tick = cpu_cycles / tb_div`) at entry to [`crate::engine::Ppc32Jit::step_block`].
    ///
    /// Returning `None` indicates `Timebase` does not advance intra-block (read `state.tb` directly).
    #[inline]
    fn jit_timebase_clock(&self) -> Option<(u64, u64)> {
        None
    }
}

/// Host-side environment borrowed by `extern "C"` slow-path trampolines during one block call.
pub struct JitEnv<'a, B: JitBus> {
    pub core: &'a mut Ppc32Cpu,
    pub bus: &'a mut B,
    /// Written physical RAM byte ranges `(start_pa, byte_len)` that hit an active 64-byte code line.
    pub invalidated_ranges: &'a mut Vec<(u32, u32)>,
}

/// Type-erased slow-path load trampoline signature.
pub type HelperLoadFn = unsafe extern "C" fn(
    ctx: *mut JitContext,
    ea: u32,
    kind: u32,
    insn_pc: u32,
    insn_word: u32,
    insn_idx: u32,
) -> u64;

/// Type-erased slow-path store trampoline signature.
pub type HelperStoreFn = unsafe extern "C" fn(
    ctx: *mut JitContext,
    ea: u32,
    val: u64,
    kind: u32,
    insn_pc: u32,
    insn_word: u32,
    insn_idx: u32,
) -> u32;

/// Type-erased fallback instruction trampoline signature.
pub type HelperFallbackFn =
    unsafe extern "C" fn(ctx: *mut JitContext, insn_pc: u32, insn_word: u32, insn_idx: u32) -> u32;

/// Entry trampoline transitioning from host C ABI into `CallConv::Tail` chained blocks.
pub type EnterTrampolineFn = unsafe extern "C" fn(entry: usize, ctx: *mut JitContext);

/// Patchable direct block-chaining edge owned by [`crate::cache::BlockCache`].
///
/// Compiled blocks read `target_entry` and `target_max_insns` directly via a baked pointer and
/// tail-call into the target block without returning to Rust when budget permits.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct ChainSlot {
    /// Compiled `CallConv::Tail` entry pointer of the target block, or `0` when unchained.
    pub target_entry: usize,
    /// Maximum instructions the target block can retire (`budget_rem >= target_max_insns` required).
    pub target_max_insns: u32,
    /// Physical start address of the target block (written to [`JitContext::cur_block_start`]).
    pub target_start_pa: u32,
    /// Physical end address of the target block (written to [`JitContext::cur_block_end`]).
    pub target_end_pa: u32,
}

/// C-layout execution context passed by pointer (`*mut JitContext`) to every compiled block.
#[repr(C)]
pub struct JitContext {
    pub state: *mut Ppc32State,
    pub tlb: *mut SoftTlb,
    pub ram_ptr: *mut u8,
    pub ram_len: u64,
    pub code_bitmap_ptr: *const u64,
    pub code_bitmap_words: u64,
    pub cur_block_start: u32,
    pub cur_block_end: u32,
    pub exit_code: u32,
    pub retired_insns: u32,
    pub budget_rem: u32,
    /// Active `lwarx`/`stwcx.` physical reservation address, or `u32::MAX` when no reservation.
    pub reservation_pa: u32,
    /// Cache-line granule mask (`!(profile.cache_line_size - 1)`) for `stwcx.` matching.
    pub granule_mask: u32,
    pub last_chain_slot: *mut ChainSlot,
    /// Board CPU cycle counter at entry to `step_block` (`0` when `tb_div == 0`).
    pub tb_base_cycles: u64,
    /// Board CPU-cycles-per-Timebase-tick divisor (`0` = read `state.tb` directly).
    pub tb_div: u64,
    /// Constant `state.tb.wrapping_sub(tb_base_cycles / tb_div)` at entry to `step_block`.
    pub tb_offset: u64,
    pub env: *mut c_void,
    pub helper_load: HelperLoadFn,
    pub helper_store: HelperStoreFn,
    pub helper_fallback: HelperFallbackFn,
}
