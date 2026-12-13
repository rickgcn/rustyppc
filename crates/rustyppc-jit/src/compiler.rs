//! Cranelift IR compiler translating 32-bit `PowerPC` basic blocks into native host code.

use core::mem::offset_of;

use cranelift_codegen::ir::condcodes::IntCC;
use cranelift_codegen::ir::{
    AbiParam, Block, InstBuilder, MemFlagsData, Signature, Type, Value, types,
};
use cranelift_codegen::isa::CallConv;
use cranelift_frontend::{FunctionBuilder, FunctionBuilderContext};
use cranelift_jit::JITModule;
use cranelift_module::{Linkage, Module};
use rustyppc_cpu::ppc::exception::msr;
use rustyppc_cpu::ppc::exec::{XER_CA, XER_OV};
use rustyppc_cpu::ppc::insn::Insn;
use rustyppc_cpu::ppc::spr;
use rustyppc_cpu::ppc::state::Ppc32State;
use rustyppc_cpu::ppc::tlb::{
    NO_DCBZ_LINE, SoftTlb, TAG_USER, TAG_VALID, TLB_INDEX_MASK, TlbEntry,
};

use crate::context::{
    BlockExit, BlockKey, ChainSlot, EnterTrampolineFn, JitContext, LoadKind, MAX_BLOCK_INSNS,
    StoreKind, ctx_flags,
};

const BO_IGNORE_COND: u8 = 0b1_0000;
const BO_COND_TRUE: u8 = 0b0_1000;
const BO_IGNORE_CTR: u8 = 0b0_0100;
const BO_CTR_ZERO: u8 = 0b0_0010;
/// `HID0[DCE]` (Data Cache Enable, MSB-0 bit 17; `MPC750UM Table 2-4`).
const HID0_DCE: u32 = 1 << (31 - 17);
/// Maximum number of inline memory operations per compiled block to bound Cranelift regalloc time.
const MAX_BLOCK_MEM_OPS: usize = 8;

/// Result of compiling one basic block into executable host machine code.
#[derive(Debug, Clone, Copy)]
pub struct CompiledBlock {
    /// Entry pointer of the compiled `CallConv::Tail` block function.
    pub entry: usize,
    /// Maximum number of guest instructions this block can retire in one call.
    pub max_insns: u32,
    /// Pinned 2-slot outgoing direct-chain table owned by `BlockCache`.
    pub chain_slots: *mut [ChainSlot; 2],
}

/// Reusable Cranelift IR compiler state for translating `PowerPC` instruction slices.
pub struct BlockCompiler {
    fb_ctx: FunctionBuilderContext,
    ctx: cranelift_codegen::Context,
    next_func_id: u64,
}

impl Default for BlockCompiler {
    fn default() -> Self {
        Self::new()
    }
}

impl BlockCompiler {
    pub fn new() -> Self {
        Self {
            fb_ctx: FunctionBuilderContext::new(),
            ctx: cranelift_codegen::Context::new(),
            next_func_id: 0,
        }
    }

    /// Scans guest instructions starting at `key.phys_pc` (staying within the same 4 KiB page)
    /// and returns `(insn_words, ends_before_time_read)`.
    ///
    /// Returns an empty vector if the very first instruction is a timebase/decrementer read
    /// (`mftb`/`mftbu`/`mfdec`) so the engine executes it directly via the single-step interpreter
    /// with exact cycle-synced `TB`/`DEC`.
    pub fn scan_block<F>(key: BlockKey, mut fetch_word: F) -> Vec<u32>
    where
        F: FnMut(u32) -> Option<u32>,
    {
        let page_base = key.phys_pc & !0x0FFF;
        let mut words = Vec::with_capacity(16);
        let mut mem_ops = 0usize;

        for idx in 0..MAX_BLOCK_INSNS {
            let pa = key.phys_pc.wrapping_add((idx as u32) * 4);
            if (pa & !0x0FFF) != page_base {
                break;
            }
            let Some(word) = fetch_word(pa) else {
                break;
            };
            let insn = Insn(word);
            if is_time_sensitive_read(insn) {
                // Stop before `mftb`/`mftbu`/`mfdec` so `TB`/`DEC` advance to the exact cycle.
                break;
            }
            words.push(word);
            match classify_insn(insn, key.flags) {
                InsnClass::NativeContinue => {
                    if is_mem_op(insn) {
                        mem_ops += 1;
                        if mem_ops >= MAX_BLOCK_MEM_OPS {
                            break;
                        }
                    }
                }
                InsnClass::NativeTerminate | InsnClass::FallbackTerminate => break,
            }
        }
        words
    }

    /// Compiles the host-C-ABI entry trampoline (`extern "C" fn(entry: usize, ctx: *mut JitContext)`)
    /// that invokes a `CallConv::Tail` compiled block chain and returns when the chain exits.
    pub fn compile_enter_trampoline(
        &mut self,
        module: &mut JITModule,
    ) -> Result<EnterTrampolineFn, String> {
        let target_config = module.target_config();
        let ptr_ty = target_config.pointer_type();
        let c_conv = CallConv::triple_default(module.isa().triple());

        let mut sig = Signature::new(c_conv);
        sig.params.push(AbiParam::new(ptr_ty)); // entry
        sig.params.push(AbiParam::new(ptr_ty)); // ctx

        let name = format!("ppc_enter_trampoline_{}", self.next_func_id);
        self.next_func_id = self.next_func_id.wrapping_add(1);

        let func_id = module
            .declare_function(&name, Linkage::Local, &sig)
            .map_err(|e| format!("declare_function trampoline failed: {e}"))?;

        module.clear_context(&mut self.ctx);
        self.ctx.func.signature = sig;

        {
            let mut b = FunctionBuilder::new(&mut self.ctx.func, &mut self.fb_ctx);
            let entry_block = b.create_block();
            b.append_block_params_for_function_params(entry_block);
            b.switch_to_block(entry_block);
            b.seal_block(entry_block);

            let target_entry = b.block_params(entry_block)[0];
            let jit_ctx = b.block_params(entry_block)[1];

            let mut tail_sig = Signature::new(CallConv::Tail);
            tail_sig.params.push(AbiParam::new(ptr_ty));
            let tail_sig_ref = b.import_signature(tail_sig);
            let _ = b
                .ins()
                .call_indirect(tail_sig_ref, target_entry, &[jit_ctx]);
            b.ins().return_(&[]);
            b.finalize(target_config);
        }

        let def_res = module.define_function(func_id, &mut self.ctx);
        module.clear_context(&mut self.ctx);
        def_res.map_err(|e| format!("define_function trampoline failed: {e}"))?;
        module
            .finalize_definitions()
            .map_err(|e| format!("finalize_definitions trampoline failed: {e}"))?;

        let code_ptr = module.get_finalized_function(func_id);
        // SAFETY: `JITModule::get_finalized_function` returns a valid executable pointer matching
        // `EnterTrampolineFn` (`extern "C" fn(usize, *mut JitContext)`).
        let trampoline: EnterTrampolineFn = unsafe { core::mem::transmute(code_ptr) };
        Ok(trampoline)
    }

    /// Compiles `words` for `key` into executable `CallConv::Tail` code inside `module`.
    pub fn compile(
        &mut self,
        module: &mut JITModule,
        key: BlockKey,
        words: &[u32],
        chain_slots: *mut [ChainSlot; 2],
    ) -> Result<CompiledBlock, String> {
        let target_config = module.target_config();
        let ptr_ty = target_config.pointer_type();
        let c_call_conv = CallConv::triple_default(module.isa().triple());

        let mut sig = Signature::new(CallConv::Tail);
        sig.params.push(AbiParam::new(ptr_ty));

        let name = format!(
            "ppc_blk_{:08x}_{:x}_{}",
            key.phys_pc, key.flags, self.next_func_id
        );
        self.next_func_id = self.next_func_id.wrapping_add(1);

        let func_id = module
            .declare_function(&name, Linkage::Local, &sig)
            .map_err(|e| format!("declare_function failed: {e}"))?;

        module.clear_context(&mut self.ctx);
        self.ctx.func.signature = sig;

        {
            let mut b = FunctionBuilder::new(&mut self.ctx.func, &mut self.fb_ctx);
            let entry_block = b.create_block();
            b.append_block_params_for_function_params(entry_block);
            b.switch_to_block(entry_block);
            b.seal_block(entry_block);

            let ctx_ptr = b.block_params(entry_block)[0];
            let mut emitter =
                IrEmitter::new(&mut b, ptr_ty, c_call_conv, ctx_ptr, key, chain_slots);
            emitter.emit_block(words);
            b.finalize(target_config);
        }

        let def_res = module.define_function(func_id, &mut self.ctx);
        module.clear_context(&mut self.ctx);
        def_res.map_err(|e| format!("define_function failed: {e}"))?;
        module
            .finalize_definitions()
            .map_err(|e| format!("finalize_definitions failed: {e}"))?;

        let code_ptr = module.get_finalized_function(func_id);

        Ok(CompiledBlock {
            entry: code_ptr as usize,
            max_insns: words.len() as u32,
            chain_slots,
        })
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum InsnClass {
    NativeContinue,
    NativeTerminate,
    FallbackTerminate,
}

#[inline]
fn is_mem_op(insn: Insn) -> bool {
    match insn.opcd() {
        32..=47 | 50 | 51 | 54 | 55 => true,
        31 => matches!(
            insn.xo10(),
            20 | 23
                | 54
                | 55
                | 86
                | 87
                | 119
                | 150
                | 151
                | 183
                | 215
                | 247
                | 279
                | 311
                | 343
                | 375
                | 407
                | 439
                | 470
                | 534
                | 599
                | 631
                | 662
                | 727
                | 759
                | 790
                | 918
                | 982
                | 1014
        ),
        _ => false,
    }
}

#[inline]
fn is_time_sensitive_read(insn: Insn) -> bool {
    if insn.opcd() != 31 {
        return false;
    }
    // Stop before `mfspr DEC` (SPR 22) so the board syncs `DEC` to the exact cycle;
    // `mftb`/`mftbu` (xo 371, TBR 268/269) are lowered natively using `JitContext::tb_*`.
    insn.xo10() == 339 && spr::decode_spr_field(insn.spr_encoded()) == 22
}

fn classify_insn(insn: Insn, flags: u16) -> InsnClass {
    let fp_enabled = (flags & ctx_flags::FP) != 0;
    let supervisor = (flags & ctx_flags::PR) == 0;
    let dabr_inactive = (flags & ctx_flags::DABR_ACTIVE) == 0;
    let allow_multi = (flags & (ctx_flags::LE | ctx_flags::DABR_ACTIVE)) == 0;
    match insn.opcd() {
        // Integer immediate & rotate
        7 | 8 | 10 | 11 | 12 | 13 | 14 | 15 | 20 | 21 | 23 | 24..=29 => InsnClass::NativeContinue,
        // Branches
        16 | 18 => InsnClass::NativeTerminate,
        // Opcode 19: CR ops, `isync`, and `bclr`/`bcctr`
        19 => match insn.xo10() {
            0 | 33 | 129 | 150 | 193 | 225 | 257 | 289 | 417 | 449 => InsnClass::NativeContinue,
            16 | 528 => InsnClass::NativeTerminate,
            _ => InsnClass::FallbackTerminate,
        },
        // D-form scalar integer load/store
        32..=45 => InsnClass::NativeContinue,
        // Load/store multiple word (`lmw`/`stmw`) fast-path when big-endian and DABR inactive
        46 | 47 if allow_multi => InsnClass::NativeContinue,
        // D-form double-precision FPU load/store (`lfd`/`lfdu`/`stfd`/`stfdu`) when FP enabled
        50 | 51 | 54 | 55 if fp_enabled => InsnClass::NativeContinue,
        // FPU sign/move bit ops (`fneg`/`fmr`/`fnabs`/`fabs`) when FP enabled and Rc=0
        63 if fp_enabled && !insn.rc() && matches!(insn.xo10(), 40 | 72 | 136 | 264) => {
            InsnClass::NativeContinue
        }
        // Opcode 31
        31 => {
            let xo = insn.xo10();
            match xo {
                // Integer X-form
                0 | 11 | 24 | 26 | 28 | 32 | 60 | 75 | 124 | 284 | 316 | 412 | 444 | 476 | 536
                | 792 | 824 | 922 | 954 => InsnClass::NativeContinue,
                // Integer XO-form (OE=0 and OE=1)
                8 | 10 | 40 | 104 | 136 | 138 | 200 | 202 | 232 | 234 | 235 | 266 | 459 | 491
                | 520 | 522 | 552 | 616 | 648 | 650 | 712 | 714 | 744 | 746 | 747 | 778 | 971
                | 1003 => InsnClass::NativeContinue,
                // Indexed integer scalar loads/stores (normal, update, byte-reversed)
                23 | 55 | 87 | 119 | 151 | 183 | 215 | 247 | 279 | 311 | 343 | 375 | 407 | 439
                | 534 | 662 | 790 | 918 => InsnClass::NativeContinue,
                // Atomic reservation (`lwarx`, `stwcx.`) and `dcbz` fast-paths when DABR inactive
                20 | 1014 if dabr_inactive => InsnClass::NativeContinue,
                150 if insn.rc() && dabr_inactive => InsnClass::NativeContinue,
                // Indexed double-precision FPU loads/stores (`lfdx`/`lfdux`/`stfdx`/`stfdux`)
                599 | 631 | 727 | 759 if fp_enabled => InsnClass::NativeContinue,
                // Hot CR/cache/prefetch/barrier ops (`mfcr`, `dcbst`, `dcbf`, `mtcrf`, `dcbtst`,
                // `dcbt`, `mcrxr`, `sync`, `eieio`, `icbi`)
                19 | 54 | 86 | 144 | 246 | 278 | 512 | 598 | 854 | 982 => InsnClass::NativeContinue,
                // Supervisor register/cache ops (`mfmsr`, `mtmsr`, `dcbi`, `tlbsync`, `mfsr`, `mfsrin`)
                83 | 146 | 470 | 566 | 595 | 659 if supervisor => InsnClass::NativeContinue,
                // `mftb` (`TBR 268`, TBL) and `mftbu` (`TBR 269`, TBU) are user-level reads
                371 if matches!(spr::decode_spr_field(insn.spr_encoded()), 268 | 269) => {
                    InsnClass::NativeContinue
                }
                // `mfspr` for user SPRs (`XER`, `LR`, `CTR`, `TBL_RO`, `TBU_RO`) and common supervisor SPRs
                339 => match spr::decode_spr_field(insn.spr_encoded()) {
                    1 | 8 | 9 | 268 | 269 => InsnClass::NativeContinue,
                    18 | 19 | 25 | 26 | 27 | 272..=275 | 287 if supervisor => {
                        InsnClass::NativeContinue
                    }
                    _ => InsnClass::FallbackTerminate,
                },
                // `mtspr` for user SPRs (`XER`, `LR`, `CTR`) and side-effect-free supervisor SPRs
                467 => match spr::decode_spr_field(insn.spr_encoded()) {
                    1 | 8 | 9 => InsnClass::NativeContinue,
                    18 | 19 | 26 | 27 | 272..=275 if supervisor => InsnClass::NativeContinue,
                    _ => InsnClass::FallbackTerminate,
                },
                _ => InsnClass::FallbackTerminate,
            }
        }
        _ => InsnClass::FallbackTerminate,
    }
}

#[derive(Clone, Copy)]
struct CachedReg {
    val: Value,
    dirty: bool,
}

struct IrEmitter<'a, 'b> {
    b: &'a mut FunctionBuilder<'b>,
    ptr_ty: Type,
    call_conv: CallConv,
    ctx_ptr: Value,
    state_ptr: Value,
    tlb_ptr: Value,
    ram_ptr: Value,
    ram_len: Value,
    code_bm_ptr: Value,
    entry_pc: Value,
    key: BlockKey,
    chain_slots: *mut [ChainSlot; 2],
    early_ret_block: Block,
    sig_load: Option<cranelift_codegen::ir::SigRef>,
    sig_store: Option<cranelift_codegen::ir::SigRef>,
    sig_fallback: Option<cranelift_codegen::ir::SigRef>,
    sig_tail: Option<cranelift_codegen::ir::SigRef>,
    /// Block-local SSA register cache keeping hot GPR/SPR values in host registers.
    gpr_cache: [Option<CachedReg>; 32],
    cr_cache: Option<CachedReg>,
    xer_cache: Option<CachedReg>,
    lr_cache: Option<CachedReg>,
    ctr_cache: Option<CachedReg>,
}

impl<'a, 'b> IrEmitter<'a, 'b> {
    fn new(
        b: &'a mut FunctionBuilder<'b>,
        ptr_ty: Type,
        call_conv: CallConv,
        ctx_ptr: Value,
        key: BlockKey,
        chain_slots: *mut [ChainSlot; 2],
    ) -> Self {
        let trusted = MemFlagsData::new().with_notrap();
        let state_ptr = b.ins().load(
            ptr_ty,
            trusted,
            ctx_ptr,
            offset_of!(JitContext, state) as i32,
        );
        let tlb_ptr = b
            .ins()
            .load(ptr_ty, trusted, ctx_ptr, offset_of!(JitContext, tlb) as i32);
        let ram_ptr = b.ins().load(
            ptr_ty,
            trusted,
            ctx_ptr,
            offset_of!(JitContext, ram_ptr) as i32,
        );
        let ram_len = b.ins().load(
            types::I64,
            trusted,
            ctx_ptr,
            offset_of!(JitContext, ram_len) as i32,
        );
        let code_bm_ptr = b.ins().load(
            ptr_ty,
            trusted,
            ctx_ptr,
            offset_of!(JitContext, code_bitmap_ptr) as i32,
        );
        let entry_pc = b.ins().load(
            types::I32,
            trusted,
            state_ptr,
            offset_of!(Ppc32State, pc) as i32,
        );
        let early_ret_block = b.create_block();

        Self {
            b,
            ptr_ty,
            call_conv,
            ctx_ptr,
            state_ptr,
            tlb_ptr,
            ram_ptr,
            ram_len,
            code_bm_ptr,
            entry_pc,
            key,
            chain_slots,
            early_ret_block,
            sig_load: None,
            sig_store: None,
            sig_fallback: None,
            sig_tail: None,
            gpr_cache: [None; 32],
            cr_cache: None,
            xer_cache: None,
            lr_cache: None,
            ctr_cache: None,
        }
    }

    fn emit_block(&mut self, words: &[u32]) {
        let mut terminated = false;

        for (idx, &word) in words.iter().enumerate() {
            let insn = Insn(word);
            let idx_u32 = idx as u32;
            if self.emit_insn(insn, idx_u32) {
                terminated = true;
                break;
            }
        }

        if !terminated {
            let count = words.len() as u32;
            let next_pc = self.b.ins().iadd_imm_s(self.entry_pc, i64::from(count * 4));
            let next_pa = self.key.phys_pc.wrapping_add(count * 4);
            let cross_page_virt = (self.key.flags & ctx_flags::IR) != 0
                && (next_pa & !0x0FFF) != (self.key.phys_pc & !0x0FFF);
            let slot = (!cross_page_virt).then(|| self.chain_slot_ptr(0));
            self.emit_normal_exit(next_pc, count, slot);
        }

        self.b.switch_to_block(self.early_ret_block);
        self.b.seal_block(self.early_ret_block);
        self.b.ins().return_(&[]);
    }

    #[inline]
    fn chain_slot_ptr(&self, idx: usize) -> *mut ChainSlot {
        debug_assert!(idx < 2);
        // SAFETY: `self.chain_slots` points to a pinned `[ChainSlot; 2]` owned by `BlockCache`.
        unsafe { (&raw mut (*self.chain_slots)[idx]) }
    }

    fn sig_tail_block(&mut self) -> cranelift_codegen::ir::SigRef {
        if let Some(s) = self.sig_tail {
            return s;
        }
        let mut sig = Signature::new(CallConv::Tail);
        sig.params.push(AbiParam::new(self.ptr_ty));
        let sr = self.b.import_signature(sig);
        self.sig_tail = Some(sr);
        sr
    }

    /// Commits dirty registers and updates `state.cycles`, `ctx.retired_insns`, and `ctx.budget_rem`,
    /// returning the updated `budget_rem`.
    fn emit_commit_retire(&mut self, retired: u32) -> Value {
        self.flush_dirty_to_state();
        let trusted = MemFlagsData::new().with_notrap();
        let old_cycles = self.b.ins().load(
            types::I64,
            trusted,
            self.state_ptr,
            offset_of!(Ppc32State, cycles) as i32,
        );
        let new_cycles = self.b.ins().iadd_imm_s(old_cycles, i64::from(retired));
        self.b.ins().store(
            trusted,
            new_cycles,
            self.state_ptr,
            offset_of!(Ppc32State, cycles) as i32,
        );
        let old_retired = self.b.ins().load(
            types::I32,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, retired_insns) as i32,
        );
        let new_retired = self.b.ins().iadd_imm_s(old_retired, i64::from(retired));
        self.b.ins().store(
            trusted,
            new_retired,
            self.ctx_ptr,
            offset_of!(JitContext, retired_insns) as i32,
        );
        let old_budget = self.b.ins().load(
            types::I32,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, budget_rem) as i32,
        );
        let new_budget = self.b.ins().iadd_imm_s(old_budget, -i64::from(retired));
        self.b.ins().store(
            trusted,
            new_budget,
            self.ctx_ptr,
            offset_of!(JitContext, budget_rem) as i32,
        );
        new_budget
    }

    /// Stores `next_pc` and either tail-calls the patched target in `chain_slot` or exits cleanly
    /// back to `Ppc32Jit::step_block_raw`.
    fn emit_exit_to_target(
        &mut self,
        next_pc: Value,
        new_budget: Value,
        chain_slot: Option<*mut ChainSlot>,
    ) {
        let trusted = MemFlagsData::new().with_notrap();
        self.b.ins().store(
            trusted,
            next_pc,
            self.state_ptr,
            offset_of!(Ppc32State, pc) as i32,
        );

        let Some(slot_raw) = chain_slot else {
            let null_ptr = self.b.ins().iconst(self.ptr_ty, 0);
            self.b.ins().store(
                trusted,
                null_ptr,
                self.ctx_ptr,
                offset_of!(JitContext, last_chain_slot) as i32,
            );
            let ok = self
                .b
                .ins()
                .iconst(types::I32, i64::from(BlockExit::Normal as u32));
            self.b.ins().store(
                trusted,
                ok,
                self.ctx_ptr,
                offset_of!(JitContext, exit_code) as i32,
            );
            self.b.ins().return_(&[]);
            return;
        };

        let slot_ptr = self.b.ins().iconst(self.ptr_ty, slot_raw as usize as i64);
        let target_entry = self.b.ins().load(
            self.ptr_ty,
            trusted,
            slot_ptr,
            offset_of!(ChainSlot, target_entry) as i32,
        );
        let has_target = self.b.ins().icmp_imm_s(IntCC::NotEqual, target_entry, 0);

        let target_max = self.b.ins().load(
            types::I32,
            trusted,
            slot_ptr,
            offset_of!(ChainSlot, target_max_insns) as i32,
        );
        let enough_budget =
            self.b
                .ins()
                .icmp(IntCC::UnsignedGreaterThanOrEqual, new_budget, target_max);
        let can_chain = self.b.ins().band(has_target, enough_budget);

        let chain_block = self.b.create_block();
        let exit_block = self.b.create_block();
        self.b
            .ins()
            .brif(can_chain, chain_block, &[], exit_block, &[]);

        // Direct tail-call into target block (zero stack growth, zero Rust dispatch overhead).
        self.b.switch_to_block(chain_block);
        self.b.seal_block(chain_block);
        let start_pa = self.b.ins().load(
            types::I32,
            trusted,
            slot_ptr,
            offset_of!(ChainSlot, target_start_pa) as i32,
        );
        let end_pa = self.b.ins().load(
            types::I32,
            trusted,
            slot_ptr,
            offset_of!(ChainSlot, target_end_pa) as i32,
        );
        self.b.ins().store(
            trusted,
            start_pa,
            self.ctx_ptr,
            offset_of!(JitContext, cur_block_start) as i32,
        );
        self.b.ins().store(
            trusted,
            end_pa,
            self.ctx_ptr,
            offset_of!(JitContext, cur_block_end) as i32,
        );
        let tail_sig = self.sig_tail_block();
        self.b
            .ins()
            .return_call_indirect(tail_sig, target_entry, &[self.ctx_ptr]);

        // Unchained or budget exhausted: report `slot_ptr` so `step_block_raw` can patch it immediately.
        self.b.switch_to_block(exit_block);
        self.b.seal_block(exit_block);
        self.b.ins().store(
            trusted,
            slot_ptr,
            self.ctx_ptr,
            offset_of!(JitContext, last_chain_slot) as i32,
        );
        let ok = self
            .b
            .ins()
            .iconst(types::I32, i64::from(BlockExit::Normal as u32));
        self.b.ins().store(
            trusted,
            ok,
            self.ctx_ptr,
            offset_of!(JitContext, exit_code) as i32,
        );
        self.b.ins().return_(&[]);
    }

    fn emit_normal_exit(
        &mut self,
        next_pc: Value,
        retired: u32,
        chain_slot: Option<*mut ChainSlot>,
    ) {
        let new_budget = self.emit_commit_retire(retired);
        self.emit_exit_to_target(next_pc, new_budget, chain_slot);
    }

    // --- Block-local SSA state register cache ---

    /// Writes all currently-dirty cached GPR/CR/XER/LR/CTR values back to `Ppc32State` without
    /// evicting them from the SSA cache (used on cold helper paths and block epilogues).
    fn flush_dirty_to_state(&mut self) {
        let trusted = MemFlagsData::new().with_notrap();
        for reg in 0..32 {
            if let Some(c) = self.gpr_cache[reg]
                && c.dirty
            {
                let off = (offset_of!(Ppc32State, gpr) + reg * 4) as i32;
                self.b.ins().store(trusted, c.val, self.state_ptr, off);
            }
        }
        if let Some(c) = self.cr_cache
            && c.dirty
        {
            self.b.ins().store(
                trusted,
                c.val,
                self.state_ptr,
                offset_of!(Ppc32State, cr) as i32,
            );
        }
        if let Some(c) = self.xer_cache
            && c.dirty
        {
            self.b.ins().store(
                trusted,
                c.val,
                self.state_ptr,
                offset_of!(Ppc32State, xer) as i32,
            );
        }
        if let Some(c) = self.lr_cache
            && c.dirty
        {
            self.b.ins().store(
                trusted,
                c.val,
                self.state_ptr,
                offset_of!(Ppc32State, lr) as i32,
            );
        }
        if let Some(c) = self.ctr_cache
            && c.dirty
        {
            self.b.ins().store(
                trusted,
                c.val,
                self.state_ptr,
                offset_of!(Ppc32State, ctr) as i32,
            );
        }
    }

    #[inline]
    fn store_gpr_raw(&mut self, reg: usize, val: Value) {
        let off = (offset_of!(Ppc32State, gpr) + reg * 4) as i32;
        self.b
            .ins()
            .store(MemFlagsData::new().with_notrap(), val, self.state_ptr, off);
    }

    #[inline]
    fn load_gpr(&mut self, reg: usize) -> Value {
        if let Some(c) = self.gpr_cache[reg] {
            return c.val;
        }
        let off = (offset_of!(Ppc32State, gpr) + reg * 4) as i32;
        let val = self.b.ins().load(
            types::I32,
            MemFlagsData::new().with_notrap(),
            self.state_ptr,
            off,
        );
        self.gpr_cache[reg] = Some(CachedReg { val, dirty: false });
        val
    }

    #[inline]
    fn store_gpr(&mut self, reg: usize, val: Value) {
        self.gpr_cache[reg] = Some(CachedReg { val, dirty: true });
    }

    #[inline]
    fn load_fpr(&mut self, reg: usize) -> Value {
        let off = (offset_of!(Ppc32State, fpr) + reg * 8) as i32;
        self.b.ins().load(
            types::I64,
            MemFlagsData::new().with_notrap(),
            self.state_ptr,
            off,
        )
    }

    #[inline]
    fn store_fpr(&mut self, reg: usize, val: Value) {
        let off = (offset_of!(Ppc32State, fpr) + reg * 8) as i32;
        self.b
            .ins()
            .store(MemFlagsData::new().with_notrap(), val, self.state_ptr, off);
    }

    #[inline]
    fn load_u32_field(&mut self, offset: usize) -> Value {
        self.b.ins().load(
            types::I32,
            MemFlagsData::new().with_notrap(),
            self.state_ptr,
            offset as i32,
        )
    }

    #[inline]
    fn store_u32_field(&mut self, offset: usize, val: Value) {
        self.b.ins().store(
            MemFlagsData::new().with_notrap(),
            val,
            self.state_ptr,
            offset as i32,
        );
    }

    #[inline]
    fn load_cr(&mut self) -> Value {
        if let Some(c) = self.cr_cache {
            return c.val;
        }
        let val = self.load_u32_field(offset_of!(Ppc32State, cr));
        self.cr_cache = Some(CachedReg { val, dirty: false });
        val
    }

    #[inline]
    fn store_cr(&mut self, val: Value) {
        self.cr_cache = Some(CachedReg { val, dirty: true });
    }

    #[inline]
    fn load_xer(&mut self) -> Value {
        if let Some(c) = self.xer_cache {
            return c.val;
        }
        let val = self.load_u32_field(offset_of!(Ppc32State, xer));
        self.xer_cache = Some(CachedReg { val, dirty: false });
        val
    }

    #[inline]
    fn store_xer(&mut self, val: Value) {
        self.xer_cache = Some(CachedReg { val, dirty: true });
    }

    #[inline]
    fn load_lr(&mut self) -> Value {
        if let Some(c) = self.lr_cache {
            return c.val;
        }
        let val = self.load_u32_field(offset_of!(Ppc32State, lr));
        self.lr_cache = Some(CachedReg { val, dirty: false });
        val
    }

    #[inline]
    fn store_lr(&mut self, val: Value) {
        self.lr_cache = Some(CachedReg { val, dirty: true });
    }

    #[inline]
    fn load_ctr(&mut self) -> Value {
        if let Some(c) = self.ctr_cache {
            return c.val;
        }
        let val = self.load_u32_field(offset_of!(Ppc32State, ctr));
        self.ctr_cache = Some(CachedReg { val, dirty: false });
        val
    }

    #[inline]
    fn store_ctr(&mut self, val: Value) {
        self.ctr_cache = Some(CachedReg { val, dirty: true });
    }

    // --- CR / XER helpers ---

    fn emit_set_cr_field(&mut self, field: u8, nib: Value) {
        let shift = 28 - i64::from(field) * 4;
        let clear_mask = !(0xFu32 << (shift as u32));
        let cr = self.load_cr();
        let cleared = self.b.ins().band_imm_s(cr, i64::from(clear_mask));
        let shifted = if shift == 0 {
            nib
        } else {
            self.b.ins().ishl_imm_s(nib, shift)
        };
        let new_cr = self.b.ins().bor(cleared, shifted);
        self.store_cr(new_cr);
    }

    fn emit_cmp_cr(&mut self, crfd: u8, a: Value, b: Value, signed: bool) {
        let (lt_cc, gt_cc) = if signed {
            (IntCC::SignedLessThan, IntCC::SignedGreaterThan)
        } else {
            (IntCC::UnsignedLessThan, IntCC::UnsignedGreaterThan)
        };
        let is_lt = self.b.ins().icmp(lt_cc, a, b);
        let is_gt = self.b.ins().icmp(gt_cc, a, b);
        let is_eq = self.b.ins().icmp(IntCC::Equal, a, b);

        let lt_u = self.b.ins().uextend(types::I32, is_lt);
        let gt_u = self.b.ins().uextend(types::I32, is_gt);
        let eq_u = self.b.ins().uextend(types::I32, is_eq);

        let lt_bit = self.b.ins().ishl_imm_s(lt_u, 3);
        let gt_bit = self.b.ins().ishl_imm_s(gt_u, 2);
        let eq_bit = self.b.ins().ishl_imm_s(eq_u, 1);

        let xer = self.load_xer();
        let so_bit = self.b.ins().ushr_imm_s(xer, 31);

        let t0 = self.b.ins().bor(lt_bit, gt_bit);
        let t1 = self.b.ins().bor(eq_bit, so_bit);
        let nib = self.b.ins().bor(t0, t1);
        self.emit_set_cr_field(crfd, nib);
    }

    fn emit_update_cr0(&mut self, res: Value) {
        let zero = self.b.ins().iconst(types::I32, 0);
        self.emit_cmp_cr(0, res, zero, true);
    }

    fn emit_set_xer_ca(&mut self, carry_bool: Value) {
        let xer = self.load_xer();
        let cleared = self.b.ins().band_imm_s(xer, i64::from(!XER_CA));
        let ca_u32 = self.b.ins().uextend(types::I32, carry_bool);
        let ca_bit = self.b.ins().ishl_imm_s(ca_u32, 29);
        let new_xer = self.b.ins().bor(cleared, ca_bit);
        self.store_xer(new_xer);
    }

    fn emit_set_xer_ov(&mut self, ov_bool: Value) {
        let xer = self.load_xer();
        let cleared = self.b.ins().band_imm_s(xer, i64::from(!XER_OV));
        let ov_u32 = self.b.ins().uextend(types::I32, ov_bool);
        let ov_bit = self.b.ins().ishl_imm_s(ov_u32, 30);
        let so_bit = self.b.ins().ishl_imm_s(ov_u32, 31);
        let ov_so = self.b.ins().bor(ov_bit, so_bit);
        let new_xer = self.b.ins().bor(cleared, ov_so);
        self.store_xer(new_xer);
    }

    /// Emits `x + y + cin` returning `(res: i32, carry: i8, overflow: i8)`.
    fn emit_adc(&mut self, x: Value, y: Value, cin: Option<Value>) -> (Value, Value, Value) {
        let x64 = self.b.ins().uextend(types::I64, x);
        let y64 = self.b.ins().uextend(types::I64, y);
        let sum0 = self.b.ins().iadd(x64, y64);
        let sum = match cin {
            Some(c) => {
                let c64 = self.b.ins().uextend(types::I64, c);
                self.b.ins().iadd(sum0, c64)
            }
            None => sum0,
        };
        let res = self.b.ins().ireduce(types::I32, sum);
        let hi = self.b.ins().ushr_imm_s(sum, 32);
        let carry = self.b.ins().icmp_imm_s(IntCC::NotEqual, hi, 0);

        let x_xor_y = self.b.ins().bxor(x, y);
        let not_x_xor_y = self.b.ins().bnot(x_xor_y);
        let x_xor_res = self.b.ins().bxor(x, res);
        let ov_word = self.b.ins().band(not_x_xor_y, x_xor_res);
        let ov_sign = self.b.ins().band_imm_s(ov_word, i64::from(0x8000_0000u32));
        let ov = self.b.ins().icmp_imm_s(IntCC::NotEqual, ov_sign, 0);
        (res, carry, ov)
    }

    fn emit_sra(&mut self, insn: Insn, sh: Value) {
        let src = self.load_gpr(insn.rs());
        let zero = self.b.ins().iconst(types::I32, 0);
        let neg = self.b.ins().icmp(IntCC::SignedLessThan, src, zero);
        let neg_fill = self.b.ins().sshr_imm_s(src, 31);

        let is_zero = self.b.ins().icmp_imm_s(IntCC::Equal, sh, 0);
        let is_ge32 = self
            .b
            .ins()
            .icmp_imm_s(IntCC::UnsignedGreaterThanOrEqual, sh, 32);

        let shifted = self.b.ins().sshr(src, sh);
        let res_nz = self.b.ins().select(is_ge32, neg_fill, shifted);
        let res = self.b.ins().select(is_zero, src, res_nz);

        // Carry = neg && (sh >= 32 || (sh > 0 && (src & ((1 << sh) - 1)) != 0))
        let one = self.b.ins().iconst(types::I32, 1);
        let sh_mask = self.b.ins().ishl(one, sh);
        let low_mask = self.b.ins().iadd_imm_s(sh_mask, -1);
        let lost = self.b.ins().band(src, low_mask);
        let lost_nz = self.b.ins().icmp_imm_s(IntCC::NotEqual, lost, 0);
        let ca_mid = self.b.ins().band(neg, lost_nz);
        let ca_nz = self.b.ins().select(is_ge32, neg, ca_mid);
        let false_v = self.b.ins().iconst(types::I8, 0);
        let carry = self.b.ins().select(is_zero, false_v, ca_nz);

        self.store_gpr(insn.ra(), res);
        self.emit_set_xer_ca(carry);
        if insn.rc() {
            self.emit_update_cr0(res);
        }
    }

    // --- Helper call signatures ---

    fn sig_helper_load(&mut self) -> cranelift_codegen::ir::SigRef {
        if let Some(s) = self.sig_load {
            return s;
        }
        let mut sig = Signature::new(self.call_conv);
        sig.params.push(AbiParam::new(self.ptr_ty)); // ctx
        sig.params.push(AbiParam::new(types::I32)); // ea
        sig.params.push(AbiParam::new(types::I32)); // kind
        sig.params.push(AbiParam::new(types::I32)); // insn_pc
        sig.params.push(AbiParam::new(types::I32)); // insn_word
        sig.params.push(AbiParam::new(types::I32)); // insn_idx
        sig.returns.push(AbiParam::new(types::I64)); // val
        let sr = self.b.import_signature(sig);
        self.sig_load = Some(sr);
        sr
    }

    fn sig_helper_store(&mut self) -> cranelift_codegen::ir::SigRef {
        if let Some(s) = self.sig_store {
            return s;
        }
        let mut sig = Signature::new(self.call_conv);
        sig.params.push(AbiParam::new(self.ptr_ty)); // ctx
        sig.params.push(AbiParam::new(types::I32)); // ea
        sig.params.push(AbiParam::new(types::I64)); // val
        sig.params.push(AbiParam::new(types::I32)); // kind
        sig.params.push(AbiParam::new(types::I32)); // insn_pc
        sig.params.push(AbiParam::new(types::I32)); // insn_word
        sig.params.push(AbiParam::new(types::I32)); // insn_idx
        sig.returns.push(AbiParam::new(types::I32)); // exit_code
        let sr = self.b.import_signature(sig);
        self.sig_store = Some(sr);
        sr
    }

    fn sig_helper_fallback(&mut self) -> cranelift_codegen::ir::SigRef {
        if let Some(s) = self.sig_fallback {
            return s;
        }
        let mut sig = Signature::new(self.call_conv);
        sig.params.push(AbiParam::new(self.ptr_ty)); // ctx
        sig.params.push(AbiParam::new(types::I32)); // insn_pc
        sig.params.push(AbiParam::new(types::I32)); // insn_word
        sig.params.push(AbiParam::new(types::I32)); // insn_idx
        sig.returns.push(AbiParam::new(types::I32)); // exit_code
        let sr = self.b.import_signature(sig);
        self.sig_fallback = Some(sr);
        sr
    }

    // --- Memory fast-path + slow-path emission ---

    fn emit_load(
        &mut self,
        ea: Value,
        kind: LoadKind,
        insn: Insn,
        idx: u32,
        update_ra: Option<usize>,
        dest_fpr: bool,
    ) {
        let byte_size = kind.byte_size();
        let trusted = MemFlagsData::new().with_notrap();
        let dabr_active = (self.key.flags & ctx_flags::DABR_ACTIVE) != 0;

        let slow_block = self.b.create_block();
        let merge_block = self.b.create_block();
        self.b.append_block_param(merge_block, types::I64);
        self.b.append_block_param(merge_block, types::I32); // exit_code (0 = Normal, 1 = EarlyExit)

        if dabr_active {
            self.b.ins().jump(slow_block, &[]);
        } else {
            // Combine alignment, TLB tag match (if DR=1), buffered `dcbz` line mismatch, and RAM
            // bounds into a single fast-path branch to minimize Cranelift basic blocks.
            let mut fail: Option<Value> = if byte_size > 1 {
                Some(self.b.ins().band_imm_s(ea, i64::from(byte_size - 1)))
            } else {
                None
            };

            let pa = if (self.key.flags & ctx_flags::DR) != 0 {
                let page_shift = self.b.ins().ushr_imm_s(ea, 12);
                let idx_val = self.b.ins().band_imm_s(page_shift, TLB_INDEX_MASK as i64);
                let idx_ptr = self.b.ins().uextend(self.ptr_ty, idx_val);
                let byte_off = self.b.ins().ishl_imm_s(idx_ptr, 3); // sizeof(TlbEntry) == 8
                let table_base = self
                    .b
                    .ins()
                    .iadd_imm_s(self.tlb_ptr, offset_of!(SoftTlb, dtlb_r) as i64);
                let entry_ptr = self.b.ins().iadd(table_base, byte_off);
                let tag = self.b.ins().load(
                    types::I32,
                    trusted,
                    entry_ptr,
                    offset_of!(TlbEntry, tag) as i32,
                );
                let pa_wimg = self.b.ins().load(
                    types::I32,
                    trusted,
                    entry_ptr,
                    offset_of!(TlbEntry, pa_and_wimg) as i32,
                );

                let tag_bits = TAG_VALID
                    | if (self.key.flags & ctx_flags::PR) != 0 {
                        TAG_USER
                    } else {
                        0
                    };
                let ea_page = self.b.ins().band_imm_s(ea, i64::from(!0x0FFFu32));
                let expected_tag = self.b.ins().bor_imm_s(ea_page, i64::from(tag_bits));
                let tag_diff = self.b.ins().bxor(tag, expected_tag);
                fail = Some(match fail {
                    Some(prev) => self.b.ins().bor(prev, tag_diff),
                    None => tag_diff,
                });

                let pa_base = self.b.ins().band_imm_s(pa_wimg, i64::from(!0x0FFFu32));
                let page_off = self.b.ins().band_imm_s(ea, 0x0FFF);
                self.b.ins().bor(pa_base, page_off)
            } else {
                ea
            };

            let dcbz_pa = self.b.ins().load(
                types::I32,
                trusted,
                self.tlb_ptr,
                offset_of!(SoftTlb, dcbz_base_pa) as i32,
            );
            let pa_line = self.b.ins().band_imm_s(pa, i64::from(!31u32));
            let not_dcbz = self.b.ins().icmp(IntCC::NotEqual, pa_line, dcbz_pa);

            let pa64 = self.b.ins().uextend(types::I64, pa);
            let end64 = self.b.ins().iadd_imm_s(pa64, i64::from(byte_size));
            let in_ram = self
                .b
                .ins()
                .icmp(IntCC::UnsignedLessThanOrEqual, end64, self.ram_len);
            let ram_ok = self.b.ins().band(in_ram, not_dcbz);
            let fast_ok = match fail {
                Some(f) => {
                    let guards_ok = self.b.ins().icmp_imm_s(IntCC::Equal, f, 0);
                    self.b.ins().band(guards_ok, ram_ok)
                }
                None => ram_ok,
            };

            let ram_load_block = self.b.create_block();
            self.b
                .ins()
                .brif(fast_ok, ram_load_block, &[], slow_block, &[]);
            self.b.switch_to_block(ram_load_block);
            self.b.seal_block(ram_load_block);

            let pa_ptr = if self.ptr_ty == types::I64 {
                pa64
            } else {
                self.b.ins().ireduce(self.ptr_ty, pa64)
            };
            let addr = self.b.ins().iadd(self.ram_ptr, pa_ptr);
            let loaded_i64 = match kind {
                LoadKind::U8 => {
                    let v8 = self.b.ins().load(types::I8, trusted, addr, 0);
                    self.b.ins().uextend(types::I64, v8)
                }
                LoadKind::U16 => {
                    let v16 = self.b.ins().load(types::I16, trusted, addr, 0);
                    let be16 = self.b.ins().bswap(v16);
                    self.b.ins().uextend(types::I64, be16)
                }
                LoadKind::I16SignExt => {
                    let v16 = self.b.ins().load(types::I16, trusted, addr, 0);
                    let be16 = self.b.ins().bswap(v16);
                    let s32 = self.b.ins().sextend(types::I32, be16);
                    self.b.ins().uextend(types::I64, s32)
                }
                LoadKind::U16ByteRev => {
                    // Little-endian host load of big-endian guest memory IS already byte-reversed.
                    let v16 = self.b.ins().load(types::I16, trusted, addr, 0);
                    self.b.ins().uextend(types::I64, v16)
                }
                LoadKind::U32 => {
                    let v32 = self.b.ins().load(types::I32, trusted, addr, 0);
                    let be32 = self.b.ins().bswap(v32);
                    self.b.ins().uextend(types::I64, be32)
                }
                LoadKind::U32ByteRev => {
                    let v32 = self.b.ins().load(types::I32, trusted, addr, 0);
                    self.b.ins().uextend(types::I64, v32)
                }
                LoadKind::F64 => {
                    let v64 = self.b.ins().load(types::I64, trusted, addr, 0);
                    self.b.ins().bswap(v64)
                }
            };
            let zero_exit = self.b.ins().iconst(types::I32, 0);
            self.b
                .ins()
                .jump(merge_block, &[loaded_i64.into(), zero_exit.into()]);
        }

        // Slow path
        self.b.switch_to_block(slow_block);
        self.b.seal_block(slow_block);
        self.flush_dirty_to_state();
        let sig = self.sig_helper_load();
        let fn_ptr = self.b.ins().load(
            self.ptr_ty,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, helper_load) as i32,
        );
        let kind_v = self.b.ins().iconst(types::I32, i64::from(kind as u32));
        let insn_pc = self.b.ins().iadd_imm_s(self.entry_pc, i64::from(idx * 4));
        let word_v = self.b.ins().iconst(types::I32, i64::from(insn.0));
        let idx_v = self.b.ins().iconst(types::I32, i64::from(idx));
        let call = self.b.ins().call_indirect(
            sig,
            fn_ptr,
            &[self.ctx_ptr, ea, kind_v, insn_pc, word_v, idx_v],
        );
        let slow_val = self.b.inst_results(call)[0];
        let exit_code = self.b.ins().load(
            types::I32,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, exit_code) as i32,
        );
        let is_trap = self.b.ins().icmp_imm_s(
            IntCC::UnsignedGreaterThanOrEqual,
            exit_code,
            i64::from(BlockExit::Exception as u32),
        );
        self.b.ins().brif(
            is_trap,
            self.early_ret_block,
            &[],
            merge_block,
            &[slow_val.into(), exit_code.into()],
        );

        // Merge & writeback
        self.b.switch_to_block(merge_block);
        self.b.seal_block(merge_block);
        let val64 = self.b.block_params(merge_block)[0];
        let merged_exit = self.b.block_params(merge_block)[1];

        let mut loaded_gpr32 = None;
        if dest_fpr {
            self.store_fpr(insn.rd(), val64);
        } else {
            let val32 = self.b.ins().ireduce(types::I32, val64);
            self.store_gpr(insn.rd(), val32);
            loaded_gpr32 = Some(val32);
        }
        if let Some(ra) = update_ra {
            self.store_gpr(ra, ea);
        }

        let cont_block = self.b.create_block();
        let is_early = self.b.ins().icmp_imm_s(
            IntCC::Equal,
            merged_exit,
            i64::from(BlockExit::EarlyExit as u32),
        );
        if loaded_gpr32.is_some() || update_ra.is_some() {
            let early_flush = self.b.create_block();
            self.b
                .ins()
                .brif(is_early, early_flush, &[], cont_block, &[]);
            self.b.switch_to_block(early_flush);
            self.b.seal_block(early_flush);
            if let Some(v32) = loaded_gpr32 {
                self.store_gpr_raw(insn.rd(), v32);
            }
            if let Some(ra) = update_ra {
                self.store_gpr_raw(ra, ea);
            }
            self.b.ins().jump(self.early_ret_block, &[]);
        } else {
            self.b
                .ins()
                .brif(is_early, self.early_ret_block, &[], cont_block, &[]);
        }
        self.b.switch_to_block(cont_block);
        self.b.seal_block(cont_block);
    }

    fn emit_store(
        &mut self,
        ea: Value,
        val64: Value,
        kind: StoreKind,
        insn: Insn,
        idx: u32,
        update_ra: Option<usize>,
    ) {
        let byte_size = kind.byte_size();
        let trusted = MemFlagsData::new().with_notrap();
        let dabr_active = (self.key.flags & ctx_flags::DABR_ACTIVE) != 0;

        let slow_block = self.b.create_block();
        let merge_block = self.b.create_block();
        self.b.append_block_param(merge_block, types::I32); // exit_code

        if dabr_active {
            self.b.ins().jump(slow_block, &[]);
        } else {
            let mut fail: Option<Value> = if byte_size > 1 {
                Some(self.b.ins().band_imm_s(ea, i64::from(byte_size - 1)))
            } else {
                None
            };

            let pa = if (self.key.flags & ctx_flags::DR) != 0 {
                let page_shift = self.b.ins().ushr_imm_s(ea, 12);
                let idx_val = self.b.ins().band_imm_s(page_shift, TLB_INDEX_MASK as i64);
                let idx_ptr = self.b.ins().uextend(self.ptr_ty, idx_val);
                let byte_off = self.b.ins().ishl_imm_s(idx_ptr, 3);
                let table_base = self
                    .b
                    .ins()
                    .iadd_imm_s(self.tlb_ptr, offset_of!(SoftTlb, dtlb_w) as i64);
                let entry_ptr = self.b.ins().iadd(table_base, byte_off);
                let tag = self.b.ins().load(
                    types::I32,
                    trusted,
                    entry_ptr,
                    offset_of!(TlbEntry, tag) as i32,
                );
                let pa_wimg = self.b.ins().load(
                    types::I32,
                    trusted,
                    entry_ptr,
                    offset_of!(TlbEntry, pa_and_wimg) as i32,
                );

                let tag_bits = TAG_VALID
                    | if (self.key.flags & ctx_flags::PR) != 0 {
                        TAG_USER
                    } else {
                        0
                    };
                let ea_page = self.b.ins().band_imm_s(ea, i64::from(!0x0FFFu32));
                let expected_tag = self.b.ins().bor_imm_s(ea_page, i64::from(tag_bits));
                let tag_diff = self.b.ins().bxor(tag, expected_tag);
                // Force cache-inhibited (`WIMG.I = 0b0100`) stores through the slow path so any
                // pending `dcbz` line is flushed before DMA/device visibility.
                let ci_bit = self.b.ins().band_imm_s(pa_wimg, 0b0100);
                let tlb_fail = self.b.ins().bor(tag_diff, ci_bit);
                fail = Some(match fail {
                    Some(prev) => self.b.ins().bor(prev, tlb_fail),
                    None => tlb_fail,
                });

                let pa_base = self.b.ins().band_imm_s(pa_wimg, i64::from(!0x0FFFu32));
                let page_off = self.b.ins().band_imm_s(ea, 0x0FFF);
                self.b.ins().bor(pa_base, page_off)
            } else {
                ea
            };

            let dcbz_pa = self.b.ins().load(
                types::I32,
                trusted,
                self.tlb_ptr,
                offset_of!(SoftTlb, dcbz_base_pa) as i32,
            );
            let pa_line = self.b.ins().band_imm_s(pa, i64::from(!31u32));
            let not_dcbz = self.b.ins().icmp(IntCC::NotEqual, pa_line, dcbz_pa);

            let pa64 = self.b.ins().uextend(types::I64, pa);
            let end64 = self.b.ins().iadd_imm_s(pa64, i64::from(byte_size));
            let in_ram = self
                .b
                .ins()
                .icmp(IntCC::UnsignedLessThanOrEqual, end64, self.ram_len);
            let ram_ok = self.b.ins().band(in_ram, not_dcbz);
            let fast_ok = match fail {
                Some(f) => {
                    let guards_ok = self.b.ins().icmp_imm_s(IntCC::Equal, f, 0);
                    self.b.ins().band(guards_ok, ram_ok)
                }
                None => ram_ok,
            };

            let check_smc_block = self.b.create_block();
            self.b
                .ins()
                .brif(fast_ok, check_smc_block, &[], slow_block, &[]);
            self.b.switch_to_block(check_smc_block);
            self.b.seal_block(check_smc_block);

            // Self-modifying-code check: `in_ram` guarantees `word_idx = pa >> 12 < code_bm_words`.
            let line64 = self.b.ins().ushr_imm_s(pa64, 6);
            let word_idx = self.b.ins().ushr_imm_s(line64, 6);
            let word_off_ptr = if self.ptr_ty == types::I64 {
                self.b.ins().ishl_imm_s(word_idx, 3)
            } else {
                let w32 = self.b.ins().ireduce(self.ptr_ty, word_idx);
                self.b.ins().ishl_imm_s(w32, 3)
            };
            let bm_addr = self.b.ins().iadd(self.code_bm_ptr, word_off_ptr);
            let bm_word = self.b.ins().load(types::I64, trusted, bm_addr, 0);
            let bit_pos = self.b.ins().band_imm_s(line64, 63);
            let one64 = self.b.ins().iconst(types::I64, 1);
            let bit_mask = self.b.ins().ishl(one64, bit_pos);
            let is_code = self.b.ins().band(bm_word, bit_mask);
            let not_code = self.b.ins().icmp_imm_s(IntCC::Equal, is_code, 0);
            let ram_store_block = self.b.create_block();
            self.b
                .ins()
                .brif(not_code, ram_store_block, &[], slow_block, &[]);

            // Direct RAM store
            self.b.switch_to_block(ram_store_block);
            self.b.seal_block(ram_store_block);
            let pa_ptr = if self.ptr_ty == types::I64 {
                pa64
            } else {
                self.b.ins().ireduce(self.ptr_ty, pa64)
            };
            let addr = self.b.ins().iadd(self.ram_ptr, pa_ptr);
            match kind {
                StoreKind::U8 => {
                    let v8 = self.b.ins().ireduce(types::I8, val64);
                    self.b.ins().store(trusted, v8, addr, 0);
                }
                StoreKind::U16 => {
                    let v16 = self.b.ins().ireduce(types::I16, val64);
                    let be16 = self.b.ins().bswap(v16);
                    self.b.ins().store(trusted, be16, addr, 0);
                }
                StoreKind::U16ByteRev => {
                    let v16 = self.b.ins().ireduce(types::I16, val64);
                    self.b.ins().store(trusted, v16, addr, 0);
                }
                StoreKind::U32 => {
                    let v32 = self.b.ins().ireduce(types::I32, val64);
                    let be32 = self.b.ins().bswap(v32);
                    self.b.ins().store(trusted, be32, addr, 0);
                }
                StoreKind::U32ByteRev => {
                    let v32 = self.b.ins().ireduce(types::I32, val64);
                    self.b.ins().store(trusted, v32, addr, 0);
                }
                StoreKind::F64 => {
                    let be64 = self.b.ins().bswap(val64);
                    self.b.ins().store(trusted, be64, addr, 0);
                }
            }
            let zero_exit = self.b.ins().iconst(types::I32, 0);
            self.b.ins().jump(merge_block, &[zero_exit.into()]);
        }

        // Slow path
        self.b.switch_to_block(slow_block);
        self.b.seal_block(slow_block);
        self.flush_dirty_to_state();
        let sig = self.sig_helper_store();
        let fn_ptr = self.b.ins().load(
            self.ptr_ty,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, helper_store) as i32,
        );
        let kind_v = self.b.ins().iconst(types::I32, i64::from(kind as u32));
        let insn_pc = self.b.ins().iadd_imm_s(self.entry_pc, i64::from(idx * 4));
        let word_v = self.b.ins().iconst(types::I32, i64::from(insn.0));
        let idx_v = self.b.ins().iconst(types::I32, i64::from(idx));
        let call = self.b.ins().call_indirect(
            sig,
            fn_ptr,
            &[self.ctx_ptr, ea, val64, kind_v, insn_pc, word_v, idx_v],
        );
        let exit_code = self.b.inst_results(call)[0];
        let is_trap = self.b.ins().icmp_imm_s(
            IntCC::UnsignedGreaterThanOrEqual,
            exit_code,
            i64::from(BlockExit::Exception as u32),
        );
        self.b.ins().brif(
            is_trap,
            self.early_ret_block,
            &[],
            merge_block,
            &[exit_code.into()],
        );

        // Merge & optional rA update
        self.b.switch_to_block(merge_block);
        self.b.seal_block(merge_block);
        let merged_exit = self.b.block_params(merge_block)[0];
        if let Some(ra) = update_ra {
            self.store_gpr(ra, ea);
        }

        let cont_block = self.b.create_block();
        let is_early = self.b.ins().icmp_imm_s(
            IntCC::Equal,
            merged_exit,
            i64::from(BlockExit::EarlyExit as u32),
        );
        if let Some(ra) = update_ra {
            let early_flush = self.b.create_block();
            self.b
                .ins()
                .brif(is_early, early_flush, &[], cont_block, &[]);
            self.b.switch_to_block(early_flush);
            self.b.seal_block(early_flush);
            self.store_gpr_raw(ra, ea);
            self.b.ins().jump(self.early_ret_block, &[]);
        } else {
            self.b
                .ins()
                .brif(is_early, self.early_ret_block, &[], cont_block, &[]);
        }
        self.b.switch_to_block(cont_block);
        self.b.seal_block(cont_block);
    }

    fn emit_fallback_terminate(&mut self, insn: Insn, idx: u32) {
        self.flush_dirty_to_state();
        let trusted = MemFlagsData::new().with_notrap();
        let sig = self.sig_helper_fallback();
        let fn_ptr = self.b.ins().load(
            self.ptr_ty,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, helper_fallback) as i32,
        );
        let insn_pc = self.b.ins().iadd_imm_s(self.entry_pc, i64::from(idx * 4));
        let word_v = self.b.ins().iconst(types::I32, i64::from(insn.0));
        let idx_v = self.b.ins().iconst(types::I32, i64::from(idx));
        let _ = self
            .b
            .ins()
            .call_indirect(sig, fn_ptr, &[self.ctx_ptr, insn_pc, word_v, idx_v]);
        self.b.ins().return_(&[]);
    }

    /// Inline fast-path for `sync`: pure no-op when no `dcbz` line is buffered, else falls back
    /// to `helper_fallback` to flush the buffered line and terminate the block cleanly.
    fn emit_sync(&mut self, insn: Insn, idx: u32) {
        let trusted = MemFlagsData::new().with_notrap();
        let dcbz_pa = self.b.ins().load(
            types::I32,
            trusted,
            self.tlb_ptr,
            offset_of!(SoftTlb, dcbz_base_pa) as i32,
        );
        let no_dcbz = self
            .b
            .ins()
            .icmp_imm_s(IntCC::Equal, dcbz_pa, i64::from(NO_DCBZ_LINE));
        let cont_block = self.b.create_block();
        let slow_block = self.b.create_block();
        self.b.ins().brif(no_dcbz, cont_block, &[], slow_block, &[]);

        self.b.switch_to_block(slow_block);
        self.b.seal_block(slow_block);
        self.emit_fallback_terminate(insn, idx);

        self.b.switch_to_block(cont_block);
        self.b.seal_block(cont_block);
    }

    /// Inline fast-path for `dcbst` (`is_store = false`), `dcbf` (`is_store = false`), and
    /// supervisor `dcbi` (`is_store = true`): pure no-op when `ea` hits the `SoftTlb` (or `DR=0`)
    /// and does not target a buffered `dcbz` line, else falls back to `helper_fallback`.
    fn emit_cache_op(&mut self, insn: Insn, idx: u32, is_store: bool) {
        let ea = self.emit_x_form_ea(insn, false);
        let trusted = MemFlagsData::new().with_notrap();

        let (pa, tag_ok) = if (self.key.flags & ctx_flags::DR) != 0 {
            let page_shift = self.b.ins().ushr_imm_s(ea, 12);
            let idx_val = self.b.ins().band_imm_s(page_shift, TLB_INDEX_MASK as i64);
            let idx_ptr = self.b.ins().uextend(self.ptr_ty, idx_val);
            let byte_off = self.b.ins().ishl_imm_s(idx_ptr, 3);
            let table_off = if is_store {
                offset_of!(SoftTlb, dtlb_w)
            } else {
                offset_of!(SoftTlb, dtlb_r)
            };
            let table_base = self.b.ins().iadd_imm_s(self.tlb_ptr, table_off as i64);
            let entry_ptr = self.b.ins().iadd(table_base, byte_off);
            let tag = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, tag) as i32,
            );
            let pa_wimg = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, pa_and_wimg) as i32,
            );
            let tag_bits = TAG_VALID
                | if (self.key.flags & ctx_flags::PR) != 0 {
                    TAG_USER
                } else {
                    0
                };
            let ea_page = self.b.ins().band_imm_s(ea, i64::from(!0x0FFFu32));
            let expected_tag = self.b.ins().bor_imm_s(ea_page, i64::from(tag_bits));
            let tok = self.b.ins().icmp(IntCC::Equal, tag, expected_tag);
            let pa_base = self.b.ins().band_imm_s(pa_wimg, i64::from(!0x0FFFu32));
            let page_off = self.b.ins().band_imm_s(ea, 0x0FFF);
            (self.b.ins().bor(pa_base, page_off), Some(tok))
        } else {
            (ea, None)
        };

        let dcbz_pa = self.b.ins().load(
            types::I32,
            trusted,
            self.tlb_ptr,
            offset_of!(SoftTlb, dcbz_base_pa) as i32,
        );
        let pa_line = self.b.ins().band_imm_s(pa, i64::from(!31u32));
        let not_dcbz = self.b.ins().icmp(IntCC::NotEqual, pa_line, dcbz_pa);
        let fast_ok = match tag_ok {
            Some(tok) => self.b.ins().band(tok, not_dcbz),
            None => not_dcbz,
        };

        let cont_block = self.b.create_block();
        let slow_block = self.b.create_block();
        self.b.ins().brif(fast_ok, cont_block, &[], slow_block, &[]);

        self.b.switch_to_block(slow_block);
        self.b.seal_block(slow_block);
        self.emit_fallback_terminate(insn, idx);

        self.b.switch_to_block(cont_block);
        self.b.seal_block(cont_block);
    }

    /// Inline fast-path for `icbi rA, rB`: pure no-op when `ea` translates to RAM (via `dtlb_r`
    /// or `DR=0`) and the target 64-byte line has no compiled JIT code, else falls back to
    /// `helper_fallback` to invalidate compiled blocks.
    fn emit_icbi(&mut self, insn: Insn, idx: u32) {
        let ea = self.emit_x_form_ea(insn, false);
        let trusted = MemFlagsData::new().with_notrap();

        let (pa, tag_ok) = if (self.key.flags & ctx_flags::DR) != 0 {
            let page_shift = self.b.ins().ushr_imm_s(ea, 12);
            let idx_val = self.b.ins().band_imm_s(page_shift, TLB_INDEX_MASK as i64);
            let idx_ptr = self.b.ins().uextend(self.ptr_ty, idx_val);
            let byte_off = self.b.ins().ishl_imm_s(idx_ptr, 3);
            let table_base = self
                .b
                .ins()
                .iadd_imm_s(self.tlb_ptr, offset_of!(SoftTlb, dtlb_r) as i64);
            let entry_ptr = self.b.ins().iadd(table_base, byte_off);
            let tag = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, tag) as i32,
            );
            let pa_wimg = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, pa_and_wimg) as i32,
            );
            let tag_bits = TAG_VALID
                | if (self.key.flags & ctx_flags::PR) != 0 {
                    TAG_USER
                } else {
                    0
                };
            let ea_page = self.b.ins().band_imm_s(ea, i64::from(!0x0FFFu32));
            let expected_tag = self.b.ins().bor_imm_s(ea_page, i64::from(tag_bits));
            let tok = self.b.ins().icmp(IntCC::Equal, tag, expected_tag);
            let pa_base = self.b.ins().band_imm_s(pa_wimg, i64::from(!0x0FFFu32));
            let page_off = self.b.ins().band_imm_s(ea, 0x0FFF);
            (self.b.ins().bor(pa_base, page_off), Some(tok))
        } else {
            (ea, None)
        };

        let pa64 = self.b.ins().uextend(types::I64, pa);
        let in_ram = self
            .b
            .ins()
            .icmp(IntCC::UnsignedLessThan, pa64, self.ram_len);
        let can_check_bm = match tag_ok {
            Some(tok) => self.b.ins().band(tok, in_ram),
            None => in_ram,
        };

        let check_bm_block = self.b.create_block();
        let cont_block = self.b.create_block();
        let slow_block = self.b.create_block();
        self.b
            .ins()
            .brif(can_check_bm, check_bm_block, &[], slow_block, &[]);

        self.b.switch_to_block(check_bm_block);
        self.b.seal_block(check_bm_block);
        let line64 = self.b.ins().ushr_imm_s(pa64, 6);
        let word_idx = self.b.ins().ushr_imm_s(line64, 6);
        let word_off_ptr = if self.ptr_ty == types::I64 {
            self.b.ins().ishl_imm_s(word_idx, 3)
        } else {
            let w32 = self.b.ins().ireduce(self.ptr_ty, word_idx);
            self.b.ins().ishl_imm_s(w32, 3)
        };
        let bm_addr = self.b.ins().iadd(self.code_bm_ptr, word_off_ptr);
        let bm_word = self.b.ins().load(types::I64, trusted, bm_addr, 0);
        let bit_pos = self.b.ins().band_imm_s(line64, 63);
        let one64 = self.b.ins().iconst(types::I64, 1);
        let bit_mask = self.b.ins().ishl(one64, bit_pos);
        let is_code = self.b.ins().band(bm_word, bit_mask);
        let not_code = self.b.ins().icmp_imm_s(IntCC::Equal, is_code, 0);
        self.b
            .ins()
            .brif(not_code, cont_block, &[], slow_block, &[]);

        self.b.switch_to_block(slow_block);
        self.b.seal_block(slow_block);
        self.emit_fallback_terminate(insn, idx);

        self.b.switch_to_block(cont_block);
        self.b.seal_block(cont_block);
    }

    /// Inline fast-path for supervisor `mtmsr rS`: handles no-op writes and `MSR[EE] 1 -> 0`
    /// interrupt disables without breaking the basic block; all other changes (including `EE 0 -> 1`
    /// or `BlockKey` flag transitions) fall back to `helper_fallback`.
    fn emit_mtmsr(&mut self, insn: Insn, idx: u32) {
        let rs = self.load_gpr(insn.rs());
        let new_msr = self.b.ins().band_imm_s(rs, i64::from(msr::WRITABLE_MASK));
        let old_msr = self.load_u32_field(offset_of!(Ppc32State, msr));
        let diff = self.b.ins().bxor(old_msr, new_msr);
        let non_ee_diff = self.b.ins().band_imm_s(diff, i64::from(!msr::EE));
        let not_old = self.b.ins().bnot(old_msr);
        let turned_on = self.b.ins().band(not_old, new_msr);
        let ee_enabling = self.b.ins().band_imm_s(turned_on, i64::from(msr::EE));
        let needs_slow = self.b.ins().bor(non_ee_diff, ee_enabling);
        let fast_ok = self.b.ins().icmp_imm_s(IntCC::Equal, needs_slow, 0);

        let fast_block = self.b.create_block();
        let slow_block = self.b.create_block();
        self.b.ins().brif(fast_ok, fast_block, &[], slow_block, &[]);

        self.b.switch_to_block(slow_block);
        self.b.seal_block(slow_block);
        self.emit_fallback_terminate(insn, idx);

        self.b.switch_to_block(fast_block);
        self.b.seal_block(fast_block);
        self.store_u32_field(offset_of!(Ppc32State, msr), new_msr);
    }

    /// Reads the 32-bit lower (`is_upper = false`) or upper (`is_upper = true`) half of the
    /// architectural `Timebase` (`mftb`/`mftbu` and `mfspr 268/269`), tracking intra-block board
    /// cycles when `JitContext::tb_div != 0`.
    fn emit_read_timebase(&mut self, rd: usize, is_upper: bool, idx: u32) {
        let trusted = MemFlagsData::new().with_notrap();
        let tb_div = self.b.ins().load(
            types::I64,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, tb_div) as i32,
        );
        let has_div = self.b.ins().icmp_imm_s(IntCC::NotEqual, tb_div, 0);

        let dyn_blk = self.b.create_block();
        let static_blk = self.b.create_block();
        let merge_blk = self.b.create_block();
        self.b.append_block_param(merge_blk, types::I64);
        self.b.ins().brif(has_div, dyn_blk, &[], static_blk, &[]);

        // Dynamic board clock: cur_tb = (tb_base_cycles + retired_insns + idx) / tb_div + tb_offset
        self.b.switch_to_block(dyn_blk);
        self.b.seal_block(dyn_blk);
        let base_cycles = self.b.ins().load(
            types::I64,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, tb_base_cycles) as i32,
        );
        let retired32 = self.b.ins().load(
            types::I32,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, retired_insns) as i32,
        );
        let retired64 = self.b.ins().uextend(types::I64, retired32);
        let elapsed = if idx == 0 {
            retired64
        } else {
            self.b.ins().iadd_imm_s(retired64, i64::from(idx))
        };
        let cur_cycles = self.b.ins().iadd(base_cycles, elapsed);
        let tb_tick = self.b.ins().udiv(cur_cycles, tb_div);
        let tb_offset = self.b.ins().load(
            types::I64,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, tb_offset) as i32,
        );
        let dyn_tb = self.b.ins().iadd(tb_tick, tb_offset);
        self.b.ins().jump(merge_blk, &[dyn_tb.into()]);

        // No intra-block board clock (`tb_div == 0`): read `state.tb` directly.
        self.b.switch_to_block(static_blk);
        self.b.seal_block(static_blk);
        let static_tb = self.b.ins().load(
            types::I64,
            trusted,
            self.state_ptr,
            offset_of!(Ppc32State, tb) as i32,
        );
        self.b.ins().jump(merge_blk, &[static_tb.into()]);

        self.b.switch_to_block(merge_blk);
        self.b.seal_block(merge_blk);
        let tb_val = self.b.block_params(merge_blk)[0];
        let half = if is_upper {
            let hi = self.b.ins().ushr_imm_s(tb_val, 32);
            self.b.ins().ireduce(types::I32, hi)
        } else {
            self.b.ins().ireduce(types::I32, tb_val)
        };
        self.store_gpr(rd, half);
    }

    /// Single-page aligned RAM fast-path for `lmw` (`is_load = true`) and `stmw` (`is_load = false`).
    ///
    /// Falls back cleanly to `helper_fallback` on unaligned EAs, page crossings, TLB misses,
    /// active `dcbz` lines, MMIO, or `stmw` targeting any page containing compiled code.
    fn emit_load_store_multiple(&mut self, insn: Insn, idx: u32, is_load: bool) {
        let start = if is_load { insn.rd() } else { insn.rs() };
        let count = (32 - start) as u32;
        let total_bytes = count * 4;
        let ea = self.emit_d_form_ea(insn, false);
        let trusted = MemFlagsData::new().with_notrap();

        let mut fail = self.b.ins().band_imm_s(ea, 3);

        let page_off = self.b.ins().band_imm_s(ea, 0x0FFF);
        let same_page = self.b.ins().icmp_imm_s(
            IntCC::UnsignedLessThanOrEqual,
            page_off,
            i64::from(4096 - total_bytes),
        );

        let pa = if (self.key.flags & ctx_flags::DR) != 0 {
            let page_shift = self.b.ins().ushr_imm_s(ea, 12);
            let idx_val = self.b.ins().band_imm_s(page_shift, TLB_INDEX_MASK as i64);
            let idx_ptr = self.b.ins().uextend(self.ptr_ty, idx_val);
            let byte_off = self.b.ins().ishl_imm_s(idx_ptr, 3);
            let table_off = if is_load {
                offset_of!(SoftTlb, dtlb_r)
            } else {
                offset_of!(SoftTlb, dtlb_w)
            };
            let table_base = self.b.ins().iadd_imm_s(self.tlb_ptr, table_off as i64);
            let entry_ptr = self.b.ins().iadd(table_base, byte_off);
            let tag = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, tag) as i32,
            );
            let pa_wimg = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, pa_and_wimg) as i32,
            );
            let tag_bits = TAG_VALID
                | if (self.key.flags & ctx_flags::PR) != 0 {
                    TAG_USER
                } else {
                    0
                };
            let ea_page = self.b.ins().band_imm_s(ea, i64::from(!0x0FFFu32));
            let expected_tag = self.b.ins().bor_imm_s(ea_page, i64::from(tag_bits));
            let tag_diff = self.b.ins().bxor(tag, expected_tag);
            fail = self.b.ins().bor(fail, tag_diff);
            if !is_load {
                let ci_bit = self.b.ins().band_imm_s(pa_wimg, 0b0100);
                fail = self.b.ins().bor(fail, ci_bit);
            }

            let pa_base = self.b.ins().band_imm_s(pa_wimg, i64::from(!0x0FFFu32));
            self.b.ins().bor(pa_base, page_off)
        } else {
            ea
        };

        // Ensure `[pa, pa + total_bytes)` does not overlap the buffered 32-byte `dcbz` line.
        let dcbz_pa = self.b.ins().load(
            types::I32,
            trusted,
            self.tlb_ptr,
            offset_of!(SoftTlb, dcbz_base_pa) as i32,
        );
        let pa_line_start = self.b.ins().band_imm_s(pa, i64::from(!31u32));
        let pa_end32 = self.b.ins().iadd_imm_s(pa, i64::from(total_bytes));
        let dcbz_before = self
            .b
            .ins()
            .icmp(IntCC::UnsignedLessThan, dcbz_pa, pa_line_start);
        let dcbz_after = self
            .b
            .ins()
            .icmp(IntCC::UnsignedGreaterThanOrEqual, dcbz_pa, pa_end32);
        let not_dcbz = self.b.ins().bor(dcbz_before, dcbz_after);

        let pa64 = self.b.ins().uextend(types::I64, pa);
        let end64 = self.b.ins().iadd_imm_s(pa64, i64::from(total_bytes));
        let in_ram = self
            .b
            .ins()
            .icmp(IntCC::UnsignedLessThanOrEqual, end64, self.ram_len);
        let guards_ok = self.b.ins().icmp_imm_s(IntCC::Equal, fail, 0);
        let g0 = self.b.ins().band(guards_ok, same_page);
        let g1 = self.b.ins().band(in_ram, not_dcbz);
        let fast_ok = self.b.ins().band(g0, g1);

        let slow_block = self.b.create_block();
        let fast_block = self.b.create_block();
        self.b.ins().brif(fast_ok, fast_block, &[], slow_block, &[]);

        self.b.switch_to_block(slow_block);
        self.b.seal_block(slow_block);
        self.emit_fallback_terminate(insn, idx);

        self.b.switch_to_block(fast_block);
        self.b.seal_block(fast_block);

        if !is_load {
            // For `stmw`, require zero compiled code lines in the target 4 KiB page.
            let word_idx = self.b.ins().ushr_imm_s(pa64, 12);
            let word_off_ptr = if self.ptr_ty == types::I64 {
                self.b.ins().ishl_imm_s(word_idx, 3)
            } else {
                let w32 = self.b.ins().ireduce(self.ptr_ty, word_idx);
                self.b.ins().ishl_imm_s(w32, 3)
            };
            let bm_addr = self.b.ins().iadd(self.code_bm_ptr, word_off_ptr);
            let bm_word = self.b.ins().load(types::I64, trusted, bm_addr, 0);
            let no_code = self.b.ins().icmp_imm_s(IntCC::Equal, bm_word, 0);
            let store_block = self.b.create_block();
            let smc_slow_block = self.b.create_block();
            self.b
                .ins()
                .brif(no_code, store_block, &[], smc_slow_block, &[]);

            self.b.switch_to_block(smc_slow_block);
            self.b.seal_block(smc_slow_block);
            self.emit_fallback_terminate(insn, idx);

            self.b.switch_to_block(store_block);
            self.b.seal_block(store_block);
        }

        let pa_ptr = if self.ptr_ty == types::I64 {
            pa64
        } else {
            self.b.ins().ireduce(self.ptr_ty, pa64)
        };
        let base_addr = self.b.ins().iadd(self.ram_ptr, pa_ptr);

        if is_load {
            let ra = insn.ra();
            for reg in start..32 {
                if ra == 0 || reg != ra {
                    let off = ((reg - start) * 4) as i32;
                    let raw = self.b.ins().load(types::I32, trusted, base_addr, off);
                    let val = self.b.ins().bswap(raw);
                    self.store_gpr(reg, val);
                }
            }
        } else {
            for reg in start..32 {
                let off = ((reg - start) * 4) as i32;
                let val = self.load_gpr(reg);
                let be = self.b.ins().bswap(val);
                self.b.ins().store(trusted, be, base_addr, off);
            }
        }
    }

    /// Inline RAM fast-path for `lwarx rD, rA, rB` (falls back on miss/unaligned/dcbz/MMIO).
    fn emit_lwarx(&mut self, insn: Insn, idx: u32) {
        let ea = self.emit_x_form_ea(insn, false);
        let trusted = MemFlagsData::new().with_notrap();
        let mut fail = self.b.ins().band_imm_s(ea, 3);

        let pa = if (self.key.flags & ctx_flags::DR) != 0 {
            let page_shift = self.b.ins().ushr_imm_s(ea, 12);
            let idx_val = self.b.ins().band_imm_s(page_shift, TLB_INDEX_MASK as i64);
            let idx_ptr = self.b.ins().uextend(self.ptr_ty, idx_val);
            let byte_off = self.b.ins().ishl_imm_s(idx_ptr, 3);
            let table_base = self
                .b
                .ins()
                .iadd_imm_s(self.tlb_ptr, offset_of!(SoftTlb, dtlb_r) as i64);
            let entry_ptr = self.b.ins().iadd(table_base, byte_off);
            let tag = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, tag) as i32,
            );
            let pa_wimg = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, pa_and_wimg) as i32,
            );
            let tag_bits = TAG_VALID
                | if (self.key.flags & ctx_flags::PR) != 0 {
                    TAG_USER
                } else {
                    0
                };
            let ea_page = self.b.ins().band_imm_s(ea, i64::from(!0x0FFFu32));
            let expected_tag = self.b.ins().bor_imm_s(ea_page, i64::from(tag_bits));
            let tag_diff = self.b.ins().bxor(tag, expected_tag);
            fail = self.b.ins().bor(fail, tag_diff);
            let pa_base = self.b.ins().band_imm_s(pa_wimg, i64::from(!0x0FFFu32));
            let page_off = self.b.ins().band_imm_s(ea, 0x0FFF);
            self.b.ins().bor(pa_base, page_off)
        } else {
            ea
        };

        let dcbz_pa = self.b.ins().load(
            types::I32,
            trusted,
            self.tlb_ptr,
            offset_of!(SoftTlb, dcbz_base_pa) as i32,
        );
        let pa_line = self.b.ins().band_imm_s(pa, i64::from(!31u32));
        let not_dcbz = self.b.ins().icmp(IntCC::NotEqual, pa_line, dcbz_pa);

        let pa64 = self.b.ins().uextend(types::I64, pa);
        let end64 = self.b.ins().iadd_imm_s(pa64, 4);
        let in_ram = self
            .b
            .ins()
            .icmp(IntCC::UnsignedLessThanOrEqual, end64, self.ram_len);
        let guards_ok = self.b.ins().icmp_imm_s(IntCC::Equal, fail, 0);
        let g0 = self.b.ins().band(guards_ok, in_ram);
        let fast_ok = self.b.ins().band(g0, not_dcbz);

        let slow_block = self.b.create_block();
        let fast_block = self.b.create_block();
        self.b.ins().brif(fast_ok, fast_block, &[], slow_block, &[]);

        self.b.switch_to_block(slow_block);
        self.b.seal_block(slow_block);
        self.emit_fallback_terminate(insn, idx);

        self.b.switch_to_block(fast_block);
        self.b.seal_block(fast_block);
        let pa_ptr = if self.ptr_ty == types::I64 {
            pa64
        } else {
            self.b.ins().ireduce(self.ptr_ty, pa64)
        };
        let addr = self.b.ins().iadd(self.ram_ptr, pa_ptr);
        let raw = self.b.ins().load(types::I32, trusted, addr, 0);
        let val = self.b.ins().bswap(raw);
        self.store_gpr(insn.rd(), val);
        self.b.ins().store(
            trusted,
            pa,
            self.ctx_ptr,
            offset_of!(JitContext, reservation_pa) as i32,
        );
    }

    /// Inline RAM fast-path for `stwcx. rS, rA, rB` (falls back on miss/unaligned/dcbz/SMC/MMIO).
    fn emit_stwcx(&mut self, insn: Insn, idx: u32) {
        let ea = self.emit_x_form_ea(insn, false);
        let trusted = MemFlagsData::new().with_notrap();
        let mut fail = self.b.ins().band_imm_s(ea, 3);

        let pa = if (self.key.flags & ctx_flags::DR) != 0 {
            let page_shift = self.b.ins().ushr_imm_s(ea, 12);
            let idx_val = self.b.ins().band_imm_s(page_shift, TLB_INDEX_MASK as i64);
            let idx_ptr = self.b.ins().uextend(self.ptr_ty, idx_val);
            let byte_off = self.b.ins().ishl_imm_s(idx_ptr, 3);
            let table_base = self
                .b
                .ins()
                .iadd_imm_s(self.tlb_ptr, offset_of!(SoftTlb, dtlb_w) as i64);
            let entry_ptr = self.b.ins().iadd(table_base, byte_off);
            let tag = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, tag) as i32,
            );
            let pa_wimg = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, pa_and_wimg) as i32,
            );
            let tag_bits = TAG_VALID
                | if (self.key.flags & ctx_flags::PR) != 0 {
                    TAG_USER
                } else {
                    0
                };
            let ea_page = self.b.ins().band_imm_s(ea, i64::from(!0x0FFFu32));
            let expected_tag = self.b.ins().bor_imm_s(ea_page, i64::from(tag_bits));
            let tag_diff = self.b.ins().bxor(tag, expected_tag);
            let ci_bit = self.b.ins().band_imm_s(pa_wimg, 0b0100);
            let tlb_fail = self.b.ins().bor(tag_diff, ci_bit);
            fail = self.b.ins().bor(fail, tlb_fail);
            let pa_base = self.b.ins().band_imm_s(pa_wimg, i64::from(!0x0FFFu32));
            let page_off = self.b.ins().band_imm_s(ea, 0x0FFF);
            self.b.ins().bor(pa_base, page_off)
        } else {
            ea
        };

        let dcbz_pa = self.b.ins().load(
            types::I32,
            trusted,
            self.tlb_ptr,
            offset_of!(SoftTlb, dcbz_base_pa) as i32,
        );
        let pa_line = self.b.ins().band_imm_s(pa, i64::from(!31u32));
        let not_dcbz = self.b.ins().icmp(IntCC::NotEqual, pa_line, dcbz_pa);

        let pa64 = self.b.ins().uextend(types::I64, pa);
        let end64 = self.b.ins().iadd_imm_s(pa64, 4);
        let in_ram = self
            .b
            .ins()
            .icmp(IntCC::UnsignedLessThanOrEqual, end64, self.ram_len);
        let guards_ok = self.b.ins().icmp_imm_s(IntCC::Equal, fail, 0);
        let g0 = self.b.ins().band(guards_ok, in_ram);
        let fast_ok = self.b.ins().band(g0, not_dcbz);

        let slow_block = self.b.create_block();
        let check_smc_block = self.b.create_block();
        self.b
            .ins()
            .brif(fast_ok, check_smc_block, &[], slow_block, &[]);

        self.b.switch_to_block(slow_block);
        self.b.seal_block(slow_block);
        self.emit_fallback_terminate(insn, idx);

        self.b.switch_to_block(check_smc_block);
        self.b.seal_block(check_smc_block);
        let line64 = self.b.ins().ushr_imm_s(pa64, 6);
        let word_idx = self.b.ins().ushr_imm_s(line64, 6);
        let word_off_ptr = if self.ptr_ty == types::I64 {
            self.b.ins().ishl_imm_s(word_idx, 3)
        } else {
            let w32 = self.b.ins().ireduce(self.ptr_ty, word_idx);
            self.b.ins().ishl_imm_s(w32, 3)
        };
        let bm_addr = self.b.ins().iadd(self.code_bm_ptr, word_off_ptr);
        let bm_word = self.b.ins().load(types::I64, trusted, bm_addr, 0);
        let bit_pos = self.b.ins().band_imm_s(line64, 63);
        let one64 = self.b.ins().iconst(types::I64, 1);
        let bit_mask = self.b.ins().ishl(one64, bit_pos);
        let is_code = self.b.ins().band(bm_word, bit_mask);
        let not_code = self.b.ins().icmp_imm_s(IntCC::Equal, is_code, 0);

        let smc_slow = self.b.create_block();
        let fast_exec = self.b.create_block();
        self.b.ins().brif(not_code, fast_exec, &[], smc_slow, &[]);

        self.b.switch_to_block(smc_slow);
        self.b.seal_block(smc_slow);
        self.emit_fallback_terminate(insn, idx);

        self.b.switch_to_block(fast_exec);
        self.b.seal_block(fast_exec);
        let res_pa = self.b.ins().load(
            types::I32,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, reservation_pa) as i32,
        );
        let no_res = self.b.ins().iconst(types::I32, i64::from(u32::MAX));
        self.b.ins().store(
            trusted,
            no_res,
            self.ctx_ptr,
            offset_of!(JitContext, reservation_pa) as i32,
        );
        let granule_mask = self.b.ins().load(
            types::I32,
            trusted,
            self.ctx_ptr,
            offset_of!(JitContext, granule_mask) as i32,
        );
        let has_res = self
            .b
            .ins()
            .icmp_imm_s(IntCC::NotEqual, res_pa, i64::from(u32::MAX));
        let res_g = self.b.ins().band(res_pa, granule_mask);
        let pa_g = self.b.ins().band(pa, granule_mask);
        let same_g = self.b.ins().icmp(IntCC::Equal, res_g, pa_g);
        let matched = self.b.ins().band(has_res, same_g);

        let do_store = self.b.create_block();
        let after_store = self.b.create_block();
        let rs_val = self.load_gpr(insn.rs());
        self.b.ins().brif(matched, do_store, &[], after_store, &[]);

        self.b.switch_to_block(do_store);
        self.b.seal_block(do_store);
        let pa_ptr = if self.ptr_ty == types::I64 {
            pa64
        } else {
            self.b.ins().ireduce(self.ptr_ty, pa64)
        };
        let addr = self.b.ins().iadd(self.ram_ptr, pa_ptr);
        let be = self.b.ins().bswap(rs_val);
        self.b.ins().store(trusted, be, addr, 0);
        self.b.ins().jump(after_store, &[]);

        self.b.switch_to_block(after_store);
        self.b.seal_block(after_store);
        let eq_u32 = self.b.ins().uextend(types::I32, matched);
        let eq_bit = self.b.ins().ishl_imm_s(eq_u32, 1);
        let xer = self.load_xer();
        let so_bit = self.b.ins().ushr_imm_s(xer, 31);
        let cr0_nib = self.b.ins().bor(eq_bit, so_bit);
        self.emit_set_cr_field(0, cr0_nib);
    }

    /// Inline RAM fast-path for `dcbz rA, rB` matching `SoftTlb::alloc_dcbz_line` bit-for-bit.
    fn emit_dcbz(&mut self, insn: Insn, idx: u32) {
        let ea = self.emit_x_form_ea(insn, false);
        let line_ea = self.b.ins().band_imm_s(ea, i64::from(!31u32));
        let trusted = MemFlagsData::new().with_notrap();

        // Check `HID0[DCE] != 0`
        let hid0 = self.load_u32_field(offset_of!(Ppc32State, hid0));
        let dce_bit = self.b.ins().band_imm_s(hid0, i64::from(HID0_DCE));
        let dce_ok = self.b.ins().icmp_imm_s(IntCC::NotEqual, dce_bit, 0);

        let (pa_line, tlb_ok) = if (self.key.flags & ctx_flags::DR) != 0 {
            let page_shift = self.b.ins().ushr_imm_s(line_ea, 12);
            let idx_val = self.b.ins().band_imm_s(page_shift, TLB_INDEX_MASK as i64);
            let idx_ptr = self.b.ins().uextend(self.ptr_ty, idx_val);
            let byte_off = self.b.ins().ishl_imm_s(idx_ptr, 3);
            let table_base = self
                .b
                .ins()
                .iadd_imm_s(self.tlb_ptr, offset_of!(SoftTlb, dtlb_w) as i64);
            let entry_ptr = self.b.ins().iadd(table_base, byte_off);
            let tag = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, tag) as i32,
            );
            let pa_wimg = self.b.ins().load(
                types::I32,
                trusted,
                entry_ptr,
                offset_of!(TlbEntry, pa_and_wimg) as i32,
            );
            let tag_bits = TAG_VALID
                | if (self.key.flags & ctx_flags::PR) != 0 {
                    TAG_USER
                } else {
                    0
                };
            let ea_page = self.b.ins().band_imm_s(line_ea, i64::from(!0x0FFFu32));
            let expected_tag = self.b.ins().bor_imm_s(ea_page, i64::from(tag_bits));
            let tag_diff = self.b.ins().bxor(tag, expected_tag);
            // Reject write-through (`W = 0b1000`) or cache-inhibited (`I = 0b0100`).
            let wi_bits = self.b.ins().band_imm_s(pa_wimg, 0b1100);
            let fail = self.b.ins().bor(tag_diff, wi_bits);
            let ok = self.b.ins().icmp_imm_s(IntCC::Equal, fail, 0);
            let pa_base = self.b.ins().band_imm_s(pa_wimg, i64::from(!0x0FFFu32));
            let page_off = self.b.ins().band_imm_s(line_ea, 0x0FFF);
            (self.b.ins().bor(pa_base, page_off), ok)
        } else {
            (line_ea, self.b.ins().iconst(types::I8, 1))
        };

        let pa64 = self.b.ins().uextend(types::I64, pa_line);
        let end64 = self.b.ins().iadd_imm_s(pa64, 32);
        let in_ram = self
            .b
            .ins()
            .icmp(IntCC::UnsignedLessThanOrEqual, end64, self.ram_len);
        let g0 = self.b.ins().band(dce_ok, tlb_ok);
        let fast_ok = self.b.ins().band(g0, in_ram);

        let slow_block = self.b.create_block();
        let check_new_code = self.b.create_block();
        self.b
            .ins()
            .brif(fast_ok, check_new_code, &[], slow_block, &[]);

        self.b.switch_to_block(slow_block);
        self.b.seal_block(slow_block);
        self.emit_fallback_terminate(insn, idx);

        self.b.switch_to_block(check_new_code);
        self.b.seal_block(check_new_code);
        let new_word_idx = self.b.ins().ushr_imm_s(pa64, 12);
        let new_word_off = if self.ptr_ty == types::I64 {
            self.b.ins().ishl_imm_s(new_word_idx, 3)
        } else {
            let w32 = self.b.ins().ireduce(self.ptr_ty, new_word_idx);
            self.b.ins().ishl_imm_s(w32, 3)
        };
        let new_bm_addr = self.b.ins().iadd(self.code_bm_ptr, new_word_off);
        let new_bm_word = self.b.ins().load(types::I64, trusted, new_bm_addr, 0);
        let new_no_code = self.b.ins().icmp_imm_s(IntCC::Equal, new_bm_word, 0);

        let check_old_block = self.b.create_block();
        let smc_slow1 = self.b.create_block();
        self.b
            .ins()
            .brif(new_no_code, check_old_block, &[], smc_slow1, &[]);

        self.b.switch_to_block(smc_slow1);
        self.b.seal_block(smc_slow1);
        self.emit_fallback_terminate(insn, idx);

        // Check whether an existing buffered `dcbz` line at a different address must be flushed first.
        self.b.switch_to_block(check_old_block);
        self.b.seal_block(check_old_block);
        let old_pa = self.b.ins().load(
            types::I32,
            trusted,
            self.tlb_ptr,
            offset_of!(SoftTlb, dcbz_base_pa) as i32,
        );
        let old_none = self
            .b
            .ins()
            .icmp_imm_s(IntCC::Equal, old_pa, i64::from(NO_DCBZ_LINE));
        let old_same = self.b.ins().icmp(IntCC::Equal, old_pa, pa_line);
        let skip_flush = self.b.ins().bor(old_none, old_same);

        let flush_check_block = self.b.create_block();
        let alloc_block = self.b.create_block();
        self.b
            .ins()
            .brif(skip_flush, alloc_block, &[], flush_check_block, &[]);

        self.b.switch_to_block(flush_check_block);
        self.b.seal_block(flush_check_block);
        let old_pa64 = self.b.ins().uextend(types::I64, old_pa);
        let old_end64 = self.b.ins().iadd_imm_s(old_pa64, 32);
        let old_in_ram = self
            .b
            .ins()
            .icmp(IntCC::UnsignedLessThanOrEqual, old_end64, self.ram_len);

        let flush_smc_block = self.b.create_block();
        let old_slow1 = self.b.create_block();
        self.b
            .ins()
            .brif(old_in_ram, flush_smc_block, &[], old_slow1, &[]);

        self.b.switch_to_block(old_slow1);
        self.b.seal_block(old_slow1);
        self.emit_fallback_terminate(insn, idx);

        self.b.switch_to_block(flush_smc_block);
        self.b.seal_block(flush_smc_block);
        let old_word_idx = self.b.ins().ushr_imm_s(old_pa64, 12);
        let old_word_off = if self.ptr_ty == types::I64 {
            self.b.ins().ishl_imm_s(old_word_idx, 3)
        } else {
            let w32 = self.b.ins().ireduce(self.ptr_ty, old_word_idx);
            self.b.ins().ishl_imm_s(w32, 3)
        };
        let old_bm_addr = self.b.ins().iadd(self.code_bm_ptr, old_word_off);
        let old_bm_word = self.b.ins().load(types::I64, trusted, old_bm_addr, 0);
        let old_no_code = self.b.ins().icmp_imm_s(IntCC::Equal, old_bm_word, 0);

        let do_flush_block = self.b.create_block();
        let old_slow2 = self.b.create_block();
        self.b
            .ins()
            .brif(old_no_code, do_flush_block, &[], old_slow2, &[]);

        self.b.switch_to_block(old_slow2);
        self.b.seal_block(old_slow2);
        self.emit_fallback_terminate(insn, idx);

        // Flush buffered 32 bytes (`dcbz_bytes` is already in big-endian guest byte order).
        self.b.switch_to_block(do_flush_block);
        self.b.seal_block(do_flush_block);
        let old_pa_ptr = if self.ptr_ty == types::I64 {
            old_pa64
        } else {
            self.b.ins().ireduce(self.ptr_ty, old_pa64)
        };
        let dst_addr = self.b.ins().iadd(self.ram_ptr, old_pa_ptr);
        let buf_off = offset_of!(SoftTlb, dcbz_bytes) as i32;
        for chunk in 0..4i32 {
            let off = chunk * 8;
            let q = self
                .b
                .ins()
                .load(types::I64, trusted, self.tlb_ptr, buf_off + off);
            self.b.ins().store(trusted, q, dst_addr, off);
        }
        self.b.ins().jump(alloc_block, &[]);

        // Allocate the new zeroed 32-byte line in `SoftTlb`.
        self.b.switch_to_block(alloc_block);
        self.b.seal_block(alloc_block);
        self.b.ins().store(
            trusted,
            pa_line,
            self.tlb_ptr,
            offset_of!(SoftTlb, dcbz_base_pa) as i32,
        );
        let zero64 = self.b.ins().iconst(types::I64, 0);
        for chunk in 0..4i32 {
            self.b
                .ins()
                .store(trusted, zero64, self.tlb_ptr, buf_off + chunk * 8);
        }
    }

    // --- Instruction translators (returns `true` if block terminated) ---

    fn emit_insn(&mut self, insn: Insn, idx: u32) -> bool {
        let fp_enabled = (self.key.flags & ctx_flags::FP) != 0;
        match insn.opcd() {
            // mulli rD, rA, SIMM
            7 => {
                let a = self.load_gpr(insn.ra());
                let res = self.b.ins().imul_imm_s(a, i64::from(insn.simm()));
                self.store_gpr(insn.rd(), res);
                false
            }
            // subfic rD, rA, SIMM
            8 => {
                let a = self.load_gpr(insn.ra());
                let not_a = self.b.ins().bnot(a);
                let imm = self
                    .b
                    .ins()
                    .iconst(types::I32, i64::from(insn.simm() as u32));
                let one = self.b.ins().iconst(types::I8, 1);
                let (res, ca, _) = self.emit_adc(not_a, imm, Some(one));
                self.store_gpr(insn.rd(), res);
                self.emit_set_xer_ca(ca);
                false
            }
            // cmpli crfD, L, rA, UIMM
            10 => {
                let a = self.load_gpr(insn.ra());
                let imm = self.b.ins().iconst(types::I32, i64::from(insn.uimm()));
                self.emit_cmp_cr(insn.crfd(), a, imm, false);
                false
            }
            // cmpi crfD, L, rA, SIMM
            11 => {
                let a = self.load_gpr(insn.ra());
                let imm = self
                    .b
                    .ins()
                    .iconst(types::I32, i64::from(insn.simm() as u32));
                self.emit_cmp_cr(insn.crfd(), a, imm, true);
                false
            }
            // addic / addic.
            12 | 13 => {
                let a = self.load_gpr(insn.ra());
                let imm = self
                    .b
                    .ins()
                    .iconst(types::I32, i64::from(insn.simm() as u32));
                let (res, ca, _) = self.emit_adc(a, imm, None);
                self.store_gpr(insn.rd(), res);
                self.emit_set_xer_ca(ca);
                if insn.opcd() == 13 {
                    self.emit_update_cr0(res);
                }
                false
            }
            // addi / addis
            14 | 15 => {
                let imm = if insn.opcd() == 15 {
                    u32::from(insn.uimm()) << 16
                } else {
                    insn.simm() as u32
                };
                let res = if insn.ra() == 0 {
                    self.b.ins().iconst(types::I32, i64::from(imm))
                } else {
                    let a = self.load_gpr(insn.ra());
                    self.b.ins().iadd_imm_s(a, i64::from(imm))
                };
                self.store_gpr(insn.rd(), res);
                false
            }
            // bc / bca / bcl / bcla
            16 => {
                self.emit_bc(insn, idx);
                true
            }
            // b / ba / bl / bla
            18 => {
                let insn_pc = self.b.ins().iadd_imm_s(self.entry_pc, i64::from(idx * 4));
                if insn.lk() {
                    let next_pc = self.b.ins().iadd_imm_s(insn_pc, 4);
                    self.store_lr(next_pc);
                }
                let disp = insn.li() as u32;
                let target = if insn.aa() {
                    self.b.ins().iconst(types::I32, i64::from(disp))
                } else {
                    self.b.ins().iadd_imm_s(insn_pc, i64::from(disp))
                };
                let ir_enabled = (self.key.flags & ctx_flags::IR) != 0;
                let insn_pa = self.key.phys_pc.wrapping_add(idx * 4);
                let cross_page_virt = ir_enabled
                    && (insn.aa()
                        || (insn_pa.wrapping_add(disp) & !0x0FFF) != (self.key.phys_pc & !0x0FFF));
                let slot = (!cross_page_virt).then(|| self.chain_slot_ptr(0));
                self.emit_normal_exit(target, idx + 1, slot);
                true
            }
            // Opcode 19
            19 => self.emit_opcode_19(insn, idx),
            // rlwimi / rlwimi.
            20 => {
                let rs = self.load_gpr(insn.rs());
                let ra = self.load_gpr(insn.ra());
                let rot = if insn.sh() == 0 {
                    rs
                } else {
                    self.b.ins().rotl_imm_s(rs, i64::from(insn.sh()))
                };
                let mask = rotate_mask(insn.mb(), insn.me());
                let lhs = self.b.ins().band_imm_s(rot, i64::from(mask));
                let rhs = self.b.ins().band_imm_s(ra, i64::from(!mask));
                let res = self.b.ins().bor(lhs, rhs);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                false
            }
            // rlwinm / rlwinm.
            21 => {
                let rs = self.load_gpr(insn.rs());
                let rot = if insn.sh() == 0 {
                    rs
                } else {
                    self.b.ins().rotl_imm_s(rs, i64::from(insn.sh()))
                };
                let mask = rotate_mask(insn.mb(), insn.me());
                let res = self.b.ins().band_imm_s(rot, i64::from(mask));
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                false
            }
            // rlwnm / rlwnm.
            23 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let sh = self.b.ins().band_imm_s(rb, 0x1F);
                let rot = self.b.ins().rotl(rs, sh);
                let mask = rotate_mask(insn.mb(), insn.me());
                let res = self.b.ins().band_imm_s(rot, i64::from(mask));
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                false
            }
            // ori / oris / xori / xoris / andi. / andis.
            24..=29 => {
                let src = self.load_gpr(insn.rs());
                let u = u32::from(insn.uimm());
                let (res, record) = match insn.opcd() {
                    24 => (self.b.ins().bor_imm_s(src, i64::from(u)), false),
                    25 => (self.b.ins().bor_imm_s(src, i64::from(u << 16)), false),
                    26 => (self.b.ins().bxor_imm_s(src, i64::from(u)), false),
                    27 => (self.b.ins().bxor_imm_s(src, i64::from(u << 16)), false),
                    28 => (self.b.ins().band_imm_s(src, i64::from(u)), true),
                    29 => (self.b.ins().band_imm_s(src, i64::from(u << 16)), true),
                    _ => unreachable!(),
                };
                self.store_gpr(insn.ra(), res);
                if record {
                    self.emit_update_cr0(res);
                }
                false
            }
            // Opcode 31
            31 => self.emit_opcode_31(insn, idx, fp_enabled),
            // D-form integer loads/stores (32..=45)
            32..=45 => {
                self.emit_scalar_d(insn, idx);
                false
            }
            // Load/store multiple word (`lmw`/`stmw`)
            46 | 47 if (self.key.flags & (ctx_flags::LE | ctx_flags::DABR_ACTIVE)) == 0 => {
                self.emit_load_store_multiple(insn, idx, insn.opcd() == 46);
                false
            }
            // D-form FPU double loads/stores (`lfd`/`lfdu`/`stfd`/`stfdu`)
            50 | 51 | 54 | 55 if fp_enabled => {
                let update = matches!(insn.opcd(), 51 | 55);
                let ea = self.emit_d_form_ea(insn, update);
                let update_ra = update.then_some(insn.ra());
                match insn.opcd() {
                    50 | 51 => self.emit_load(ea, LoadKind::F64, insn, idx, update_ra, true),
                    54 | 55 => {
                        let val = self.load_fpr(insn.rs());
                        self.emit_store(ea, val, StoreKind::F64, insn, idx, update_ra);
                    }
                    _ => unreachable!(),
                }
                false
            }
            // FPU bit moves (`fneg`/`fmr`/`fnabs`/`fabs`) when FP enabled & Rc=0
            63 if fp_enabled && !insn.rc() && matches!(insn.xo10(), 40 | 72 | 136 | 264) => {
                let fb = self.load_fpr(insn.rb());
                let res = match insn.xo10() {
                    72 => fb,                                                 // fmr
                    40 => self.b.ins().bxor_imm_s(fb, (1u64 << 63) as i64),   // fneg
                    264 => self.b.ins().band_imm_s(fb, !(1u64 << 63) as i64), // fabs
                    136 => self.b.ins().bor_imm_s(fb, (1u64 << 63) as i64),   // fnabs
                    _ => unreachable!(),
                };
                self.store_fpr(insn.rd(), res);
                false
            }
            _ => {
                self.emit_fallback_terminate(insn, idx);
                true
            }
        }
    }

    fn emit_d_form_ea(&mut self, insn: Insn, update: bool) -> Value {
        let imm = insn.simm() as u32;
        if !update && insn.ra() == 0 {
            self.b.ins().iconst(types::I32, i64::from(imm))
        } else {
            let base = self.load_gpr(insn.ra());
            self.b.ins().iadd_imm_s(base, i64::from(imm))
        }
    }

    fn emit_x_form_ea(&mut self, insn: Insn, update: bool) -> Value {
        let rb = self.load_gpr(insn.rb());
        if !update && insn.ra() == 0 {
            rb
        } else {
            let ra = self.load_gpr(insn.ra());
            self.b.ins().iadd(ra, rb)
        }
    }

    fn emit_scalar_d(&mut self, insn: Insn, idx: u32) {
        let opcd = insn.opcd();
        let update = matches!(opcd, 33 | 35 | 37 | 39 | 41 | 43 | 45);
        let ea = self.emit_d_form_ea(insn, update);
        let update_ra = update.then_some(insn.ra());
        match opcd {
            32 | 33 => self.emit_load(ea, LoadKind::U32, insn, idx, update_ra, false),
            34 | 35 => self.emit_load(ea, LoadKind::U8, insn, idx, update_ra, false),
            36 | 37 => {
                let v = self.load_gpr(insn.rs());
                let v64 = self.b.ins().uextend(types::I64, v);
                self.emit_store(ea, v64, StoreKind::U32, insn, idx, update_ra);
            }
            38 | 39 => {
                let v = self.load_gpr(insn.rs());
                let v64 = self.b.ins().uextend(types::I64, v);
                self.emit_store(ea, v64, StoreKind::U8, insn, idx, update_ra);
            }
            40 | 41 => self.emit_load(ea, LoadKind::U16, insn, idx, update_ra, false),
            42 | 43 => self.emit_load(ea, LoadKind::I16SignExt, insn, idx, update_ra, false),
            44 | 45 => {
                let v = self.load_gpr(insn.rs());
                let v64 = self.b.ins().uextend(types::I64, v);
                self.emit_store(ea, v64, StoreKind::U16, insn, idx, update_ra);
            }
            _ => unreachable!(),
        }
    }

    fn emit_eval_cond(&mut self, bo: u8, bi: u8) -> Value {
        if (bo & BO_IGNORE_COND) != 0 {
            return self.b.ins().iconst(types::I8, 1);
        }
        let cr = self.load_cr();
        let shift = i64::from(31 - bi);
        let bit = self.b.ins().ushr_imm_s(cr, shift);
        let masked = self.b.ins().band_imm_s(bit, 1);
        let want = i64::from(u8::from((bo & BO_COND_TRUE) != 0));
        self.b.ins().icmp_imm_s(IntCC::Equal, masked, want)
    }

    fn emit_eval_ctr_and_cond(&mut self, bo: u8, bi: u8) -> Value {
        let cond_ok = self.emit_eval_cond(bo, bi);
        if (bo & BO_IGNORE_CTR) != 0 {
            return cond_ok;
        }
        let ctr = self.load_ctr();
        let new_ctr = self.b.ins().iadd_imm_s(ctr, -1);
        self.store_ctr(new_ctr);
        let ctr_ok = if (bo & BO_CTR_ZERO) != 0 {
            self.b.ins().icmp_imm_s(IntCC::Equal, new_ctr, 0)
        } else {
            self.b.ins().icmp_imm_s(IntCC::NotEqual, new_ctr, 0)
        };
        self.b.ins().band(ctr_ok, cond_ok)
    }

    fn emit_bc(&mut self, insn: Insn, idx: u32) {
        let insn_pc = self.b.ins().iadd_imm_s(self.entry_pc, i64::from(idx * 4));
        let next_pc = self.b.ins().iadd_imm_s(insn_pc, 4);
        if insn.lk() {
            self.store_lr(next_pc);
        }
        let taken = self.emit_eval_ctr_and_cond(insn.bo(), insn.bi());
        let disp = insn.bd() as u32;
        let branch_pc = if insn.aa() {
            self.b.ins().iconst(types::I32, i64::from(disp))
        } else {
            self.b.ins().iadd_imm_s(insn_pc, i64::from(disp))
        };

        let new_budget = self.emit_commit_retire(idx + 1);

        let ir_enabled = (self.key.flags & ctx_flags::IR) != 0;
        let insn_pa = self.key.phys_pc.wrapping_add(idx * 4);
        let taken_cross = ir_enabled
            && (insn.aa()
                || (insn_pa.wrapping_add(disp) & !0x0FFF) != (self.key.phys_pc & !0x0FFF));
        let fall_cross =
            ir_enabled && (insn_pa.wrapping_add(4) & !0x0FFF) != (self.key.phys_pc & !0x0FFF);

        let taken_blk = self.b.create_block();
        let fall_blk = self.b.create_block();
        self.b.ins().brif(taken, taken_blk, &[], fall_blk, &[]);

        self.b.switch_to_block(taken_blk);
        self.b.seal_block(taken_blk);
        let slot0 = (!taken_cross).then(|| self.chain_slot_ptr(0));
        self.emit_exit_to_target(branch_pc, new_budget, slot0);

        self.b.switch_to_block(fall_blk);
        self.b.seal_block(fall_blk);
        let slot1 = (!fall_cross).then(|| self.chain_slot_ptr(1));
        self.emit_exit_to_target(next_pc, new_budget, slot1);
    }

    fn emit_opcode_19(&mut self, insn: Insn, idx: u32) -> bool {
        match insn.xo10() {
            // mcrf crfD, crfS
            0 => {
                let cr = self.load_cr();
                let shift = 28 - i64::from(insn.crfs()) * 4;
                let nib = if shift == 0 {
                    self.b.ins().band_imm_s(cr, 0xF)
                } else {
                    let s = self.b.ins().ushr_imm_s(cr, shift);
                    self.b.ins().band_imm_s(s, 0xF)
                };
                self.emit_set_cr_field(insn.crfd(), nib);
                false
            }
            // bclr / bclrl
            16 => {
                let insn_pc = self.b.ins().iadd_imm_s(self.entry_pc, i64::from(idx * 4));
                let next_pc = self.b.ins().iadd_imm_s(insn_pc, 4);
                let old_lr = self.load_lr();
                let taken = self.emit_eval_ctr_and_cond(insn.bo(), insn.bi());
                if insn.lk() {
                    self.store_lr(next_pc);
                }
                let lr_target = self.b.ins().band_imm_s(old_lr, i64::from(!3u32));
                let target = self.b.ins().select(taken, lr_target, next_pc);
                self.emit_normal_exit(target, idx + 1, None);
                true
            }
            // isync (no-op in JIT since `MSR[SE|BE]` forces single-step interpreter)
            150 => false,
            // bcctr / bcctrl
            528 => {
                let insn_pc = self.b.ins().iadd_imm_s(self.entry_pc, i64::from(idx * 4));
                let next_pc = self.b.ins().iadd_imm_s(insn_pc, 4);
                let taken = self.emit_eval_cond(insn.bo(), insn.bi());
                if insn.lk() {
                    self.store_lr(next_pc);
                }
                let ctr = self.load_ctr();
                let ctr_target = self.b.ins().band_imm_s(ctr, i64::from(!3u32));
                let target = self.b.ins().select(taken, ctr_target, next_pc);
                self.emit_normal_exit(target, idx + 1, None);
                true
            }
            // CR logical ops
            xo @ (33 | 129 | 193 | 225 | 257 | 289 | 417 | 449) => {
                let cr = self.load_cr();
                let ba_s = self.b.ins().ushr_imm_s(cr, i64::from(31 - insn.crba()));
                let a = self.b.ins().band_imm_s(ba_s, 1);
                let bb_s = self.b.ins().ushr_imm_s(cr, i64::from(31 - insn.crbb()));
                let b_v = self.b.ins().band_imm_s(bb_s, 1);
                let bit = match xo {
                    33 => {
                        let o = self.b.ins().bor(a, b_v);
                        self.b.ins().bxor_imm_s(o, 1)
                    }
                    129 => {
                        let nb = self.b.ins().bxor_imm_s(b_v, 1);
                        self.b.ins().band(a, nb)
                    }
                    193 => self.b.ins().bxor(a, b_v),
                    225 => {
                        let a_b = self.b.ins().band(a, b_v);
                        self.b.ins().bxor_imm_s(a_b, 1)
                    }
                    257 => self.b.ins().band(a, b_v),
                    289 => {
                        let x = self.b.ins().bxor(a, b_v);
                        self.b.ins().bxor_imm_s(x, 1)
                    }
                    417 => {
                        let nb = self.b.ins().bxor_imm_s(b_v, 1);
                        self.b.ins().bor(a, nb)
                    }
                    449 => self.b.ins().bor(a, b_v),
                    _ => unreachable!(),
                };
                let dst_shift = i64::from(31 - insn.crbd());
                let clear_mask = !(1u32 << (31 - insn.crbd()));
                let cleared = self.b.ins().band_imm_s(cr, i64::from(clear_mask));
                let placed = if dst_shift == 0 {
                    bit
                } else {
                    self.b.ins().ishl_imm_s(bit, dst_shift)
                };
                let new_cr = self.b.ins().bor(cleared, placed);
                self.store_cr(new_cr);
                false
            }
            _ => {
                self.emit_fallback_terminate(insn, idx);
                true
            }
        }
    }

    fn emit_opcode_31(&mut self, insn: Insn, idx: u32, fp_enabled: bool) -> bool {
        let supervisor = (self.key.flags & ctx_flags::PR) == 0;
        let dabr_inactive = (self.key.flags & ctx_flags::DABR_ACTIVE) == 0;
        let xo = insn.xo10();
        match xo {
            // cmp
            0 => {
                let a = self.load_gpr(insn.ra());
                let b = self.load_gpr(insn.rb());
                self.emit_cmp_cr(insn.crfd(), a, b, true);
                return false;
            }
            // mulhwu / mulhwu.
            11 => {
                let a = self.load_gpr(insn.ra());
                let b = self.load_gpr(insn.rb());
                let res = self.b.ins().umulhi(a, b);
                self.store_gpr(insn.rd(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // mfcr
            19 => {
                let cr = self.load_cr();
                self.store_gpr(insn.rd(), cr);
                return false;
            }
            // lwarx rD, rA, rB
            20 if dabr_inactive => {
                self.emit_lwarx(insn, idx);
                return false;
            }
            // slw / slw.
            24 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let sh = self.b.ins().band_imm_s(rb, 0x3F);
                let is_ge32 = self
                    .b
                    .ins()
                    .icmp_imm_s(IntCC::UnsignedGreaterThanOrEqual, sh, 32);
                let shifted = self.b.ins().ishl(rs, sh);
                let zero = self.b.ins().iconst(types::I32, 0);
                let res = self.b.ins().select(is_ge32, zero, shifted);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // cntlzw / cntlzw.
            26 => {
                let rs = self.load_gpr(insn.rs());
                let res = self.b.ins().clz(rs);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // and / and.
            28 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let res = self.b.ins().band(rs, rb);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // cmpl
            32 => {
                let a = self.load_gpr(insn.ra());
                let b = self.load_gpr(insn.rb());
                self.emit_cmp_cr(insn.crfd(), a, b, false);
                return false;
            }
            // dcbst / dcbf
            54 | 86 => {
                self.emit_cache_op(insn, idx, false);
                return false;
            }
            // andc / andc.
            60 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let nb = self.b.ins().bnot(rb);
                let res = self.b.ins().band(rs, nb);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // mulhw / mulhw.
            75 => {
                let a = self.load_gpr(insn.ra());
                let b = self.load_gpr(insn.rb());
                let res = self.b.ins().smulhi(a, b);
                self.store_gpr(insn.rd(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // mfmsr rD (supervisor)
            83 if supervisor => {
                let v = self.load_u32_field(offset_of!(Ppc32State, msr));
                self.store_gpr(insn.rd(), v);
                return false;
            }
            // nor / nor.
            124 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let o = self.b.ins().bor(rs, rb);
                let res = self.b.ins().bnot(o);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // mtcrf CRM, rS
            144 => {
                let crm = insn.crm();
                let mut mask = 0u32;
                for field in 0..8u32 {
                    if (crm & (1 << (7 - field))) != 0 {
                        mask |= 0xF << (28 - field * 4);
                    }
                }
                let rs = self.load_gpr(insn.rs());
                let cr = self.load_cr();
                let keep = self.b.ins().band_imm_s(cr, i64::from(!mask));
                let ins_bits = self.b.ins().band_imm_s(rs, i64::from(mask));
                let new_cr = self.b.ins().bor(keep, ins_bits);
                self.store_cr(new_cr);
                return false;
            }
            // mtmsr rS (supervisor)
            146 if supervisor => {
                self.emit_mtmsr(insn, idx);
                return false;
            }
            // stwcx. rS, rA, rB
            150 if insn.rc() && dabr_inactive => {
                self.emit_stwcx(insn, idx);
                return false;
            }
            // dcbtst / dcbt (prefetch hints; architectural no-ops)
            246 | 278 => return false,
            // eqv / eqv.
            284 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let x = self.b.ins().bxor(rs, rb);
                let res = self.b.ins().bnot(x);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // xor / xor.
            316 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let res = self.b.ins().bxor(rs, rb);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // mfspr for user SPRs (XER, LR, CTR, TBL_RO, TBU_RO) and common supervisor SPRs
            339 => {
                let spr_num = spr::decode_spr_field(insn.spr_encoded());
                if matches!(spr_num, 268 | 269) {
                    self.emit_read_timebase(insn.rd(), spr_num == 269, idx);
                    return false;
                }
                let val_opt = match spr_num {
                    1 => Some(self.load_xer()),
                    8 => Some(self.load_lr()),
                    9 => Some(self.load_ctr()),
                    18 if supervisor => Some(self.load_u32_field(offset_of!(Ppc32State, dsisr))),
                    19 if supervisor => Some(self.load_u32_field(offset_of!(Ppc32State, dar))),
                    25 if supervisor => Some(self.load_u32_field(offset_of!(Ppc32State, sdr1))),
                    26 if supervisor => Some(self.load_u32_field(offset_of!(Ppc32State, srr0))),
                    27 if supervisor => Some(self.load_u32_field(offset_of!(Ppc32State, srr1))),
                    272..=275 if supervisor => {
                        let off = offset_of!(Ppc32State, sprg) + usize::from(spr_num - 272) * 4;
                        Some(self.load_u32_field(off))
                    }
                    287 if supervisor => Some(self.load_u32_field(offset_of!(Ppc32State, pvr))),
                    _ => None,
                };
                if let Some(v) = val_opt {
                    self.store_gpr(insn.rd(), v);
                    return false;
                }
            }
            // mftb (TBR 268 = TBL) / mftbu (TBR 269 = TBU)
            371 => {
                let tbr = spr::decode_spr_field(insn.spr_encoded());
                if matches!(tbr, 268 | 269) {
                    self.emit_read_timebase(insn.rd(), tbr == 269, idx);
                    return false;
                }
            }
            // orc / orc.
            412 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let nb = self.b.ins().bnot(rb);
                let res = self.b.ins().bor(rs, nb);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // or / or.
            444 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let res = self.b.ins().bor(rs, rb);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // mtspr for user SPRs (XER, LR, CTR) and side-effect-free supervisor SPRs
            467 => {
                let spr_num = spr::decode_spr_field(insn.spr_encoded());
                let handled = match spr_num {
                    1 => {
                        let v = self.load_gpr(insn.rs());
                        let masked = self.b.ins().band_imm_s(v, i64::from(0xE000_007Fu32));
                        self.store_xer(masked);
                        true
                    }
                    8 => {
                        let v = self.load_gpr(insn.rs());
                        self.store_lr(v);
                        true
                    }
                    9 => {
                        let v = self.load_gpr(insn.rs());
                        self.store_ctr(v);
                        true
                    }
                    18 if supervisor => {
                        let v = self.load_gpr(insn.rs());
                        self.store_u32_field(offset_of!(Ppc32State, dsisr), v);
                        true
                    }
                    19 if supervisor => {
                        let v = self.load_gpr(insn.rs());
                        self.store_u32_field(offset_of!(Ppc32State, dar), v);
                        true
                    }
                    26 if supervisor => {
                        let v = self.load_gpr(insn.rs());
                        self.store_u32_field(offset_of!(Ppc32State, srr0), v);
                        true
                    }
                    27 if supervisor => {
                        let v = self.load_gpr(insn.rs());
                        self.store_u32_field(offset_of!(Ppc32State, srr1), v);
                        true
                    }
                    272..=275 if supervisor => {
                        let v = self.load_gpr(insn.rs());
                        let off = offset_of!(Ppc32State, sprg) + usize::from(spr_num - 272) * 4;
                        self.store_u32_field(off, v);
                        true
                    }
                    _ => false,
                };
                if handled {
                    return false;
                }
            }
            // dcbi rA, rB (supervisor)
            470 if supervisor => {
                self.emit_cache_op(insn, idx, true);
                return false;
            }
            // nand / nand.
            476 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let a = self.b.ins().band(rs, rb);
                let res = self.b.ins().bnot(a);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // mcrxr crfD
            512 => {
                let xer = self.load_xer();
                let nib = self.b.ins().ushr_imm_s(xer, 28);
                self.emit_set_cr_field(insn.crfd(), nib);
                let cleared = self.b.ins().band_imm_s(xer, 0x0FFF_FFFF);
                self.store_xer(cleared);
                return false;
            }
            // srw / srw.
            536 => {
                let rs = self.load_gpr(insn.rs());
                let rb = self.load_gpr(insn.rb());
                let sh = self.b.ins().band_imm_s(rb, 0x3F);
                let is_ge32 = self
                    .b
                    .ins()
                    .icmp_imm_s(IntCC::UnsignedGreaterThanOrEqual, sh, 32);
                let shifted = self.b.ins().ushr(rs, sh);
                let zero = self.b.ins().iconst(types::I32, 0);
                let res = self.b.ins().select(is_ge32, zero, shifted);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // tlbsync (supervisor no-op)
            566 if supervisor => return false,
            // mfsr rD, SR (supervisor)
            595 if supervisor => {
                let off = offset_of!(Ppc32State, sr) + insn.sr() * 4;
                let v = self.load_u32_field(off);
                self.store_gpr(insn.rd(), v);
                return false;
            }
            // sync (fast no-op when no dcbz line is pending)
            598 => {
                self.emit_sync(insn, idx);
                return false;
            }
            // mfsrin rD, rB (supervisor)
            659 if supervisor => {
                let rb = self.load_gpr(insn.rb());
                let sr_idx = self.b.ins().ushr_imm_s(rb, 28);
                let idx_ptr = self.b.ins().uextend(self.ptr_ty, sr_idx);
                let byte_off = self.b.ins().ishl_imm_s(idx_ptr, 2);
                let sr_base = self
                    .b
                    .ins()
                    .iadd_imm_s(self.state_ptr, offset_of!(Ppc32State, sr) as i64);
                let ptr = self.b.ins().iadd(sr_base, byte_off);
                let v = self
                    .b
                    .ins()
                    .load(types::I32, MemFlagsData::new().with_notrap(), ptr, 0);
                self.store_gpr(insn.rd(), v);
                return false;
            }
            // sraw / sraw.
            792 => {
                let rb = self.load_gpr(insn.rb());
                let sh = self.b.ins().band_imm_s(rb, 0x3F);
                self.emit_sra(insn, sh);
                return false;
            }
            // srawi / srawi.
            824 => {
                let sh = self.b.ins().iconst(types::I32, i64::from(insn.sh()));
                self.emit_sra(insn, sh);
                return false;
            }
            // eieio (architectural no-op on single-core interpreter/JIT)
            854 => return false,
            // extsh / extsh.
            922 => {
                let rs = self.load_gpr(insn.rs());
                let low16 = self.b.ins().ireduce(types::I16, rs);
                let res = self.b.ins().sextend(types::I32, low16);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // extsb / extsb.
            954 => {
                let rs = self.load_gpr(insn.rs());
                let low8 = self.b.ins().ireduce(types::I8, rs);
                let res = self.b.ins().sextend(types::I32, low8);
                self.store_gpr(insn.ra(), res);
                if insn.rc() {
                    self.emit_update_cr0(res);
                }
                return false;
            }
            // icbi rA, rB
            982 => {
                self.emit_icbi(insn, idx);
                return false;
            }
            // dcbz rA, rB
            1014 if dabr_inactive => {
                self.emit_dcbz(insn, idx);
                return false;
            }
            // Indexed scalar integer loads/stores
            23 | 55 | 87 | 119 | 151 | 183 | 215 | 247 | 279 | 311 | 343 | 375 | 407 | 439
            | 534 | 662 | 790 | 918 => {
                let update = matches!(xo, 55 | 119 | 183 | 247 | 311 | 375 | 439);
                let ea = self.emit_x_form_ea(insn, update);
                let update_ra = update.then_some(insn.ra());
                match xo {
                    23 | 55 => self.emit_load(ea, LoadKind::U32, insn, idx, update_ra, false),
                    87 | 119 => self.emit_load(ea, LoadKind::U8, insn, idx, update_ra, false),
                    151 | 183 => {
                        let v = self.load_gpr(insn.rs());
                        let v64 = self.b.ins().uextend(types::I64, v);
                        self.emit_store(ea, v64, StoreKind::U32, insn, idx, update_ra);
                    }
                    215 | 247 => {
                        let v = self.load_gpr(insn.rs());
                        let v64 = self.b.ins().uextend(types::I64, v);
                        self.emit_store(ea, v64, StoreKind::U8, insn, idx, update_ra);
                    }
                    279 | 311 => self.emit_load(ea, LoadKind::U16, insn, idx, update_ra, false),
                    343 | 375 => {
                        self.emit_load(ea, LoadKind::I16SignExt, insn, idx, update_ra, false)
                    }
                    407 | 439 => {
                        let v = self.load_gpr(insn.rs());
                        let v64 = self.b.ins().uextend(types::I64, v);
                        self.emit_store(ea, v64, StoreKind::U16, insn, idx, update_ra);
                    }
                    534 => self.emit_load(ea, LoadKind::U32ByteRev, insn, idx, None, false),
                    662 => {
                        let v = self.load_gpr(insn.rs());
                        let v64 = self.b.ins().uextend(types::I64, v);
                        self.emit_store(ea, v64, StoreKind::U32ByteRev, insn, idx, None);
                    }
                    790 => self.emit_load(ea, LoadKind::U16ByteRev, insn, idx, None, false),
                    918 => {
                        let v = self.load_gpr(insn.rs());
                        let v64 = self.b.ins().uextend(types::I64, v);
                        self.emit_store(ea, v64, StoreKind::U16ByteRev, insn, idx, None);
                    }
                    _ => unreachable!(),
                }
                return false;
            }
            // Indexed FPU double loads/stores (`lfdx`/`lfdux`/`stfdx`/`stfdux`)
            599 | 631 | 727 | 759 if fp_enabled => {
                let update = matches!(xo, 631 | 759);
                let ea = self.emit_x_form_ea(insn, update);
                let update_ra = update.then_some(insn.ra());
                match xo {
                    599 | 631 => self.emit_load(ea, LoadKind::F64, insn, idx, update_ra, true),
                    727 | 759 => {
                        let val = self.load_fpr(insn.rs());
                        self.emit_store(ea, val, StoreKind::F64, insn, idx, update_ra);
                    }
                    _ => unreachable!(),
                }
                return false;
            }
            _ => {}
        }

        // XO-form integer arithmetic (9-bit XO + OE)
        let xo9 = insn.xo9();
        if !matches!(
            xo9,
            8 | 10 | 40 | 104 | 136 | 138 | 200 | 202 | 232 | 234 | 235 | 266 | 459 | 491
        ) {
            self.emit_fallback_terminate(insn, idx);
            return true;
        }

        let a = self.load_gpr(insn.ra());
        let b = self.load_gpr(insn.rb());
        let ca_in_fn = |this: &mut Self| -> Value {
            let xer = this.load_xer();
            let shifted = this.b.ins().ushr_imm_s(xer, 29);
            let bit = this.b.ins().band_imm_s(shifted, 1);
            this.b.ins().ireduce(types::I8, bit)
        };

        let (res, ca_out, ov) = match xo9 {
            // subfc[o][.]
            8 => {
                let na = self.b.ins().bnot(a);
                let one = self.b.ins().iconst(types::I8, 1);
                let (r, c, o) = self.emit_adc(na, b, Some(one));
                (r, Some(c), o)
            }
            // addc[o][.]
            10 => {
                let (r, c, o) = self.emit_adc(a, b, None);
                (r, Some(c), o)
            }
            // subf[o][.]
            40 => {
                let na = self.b.ins().bnot(a);
                let one = self.b.ins().iconst(types::I8, 1);
                let (r, _, o) = self.emit_adc(na, b, Some(one));
                (r, None, o)
            }
            // neg[o][.]
            104 => {
                let na = self.b.ins().bnot(a);
                let zero = self.b.ins().iconst(types::I32, 0);
                let one = self.b.ins().iconst(types::I8, 1);
                let (r, _, o) = self.emit_adc(na, zero, Some(one));
                (r, None, o)
            }
            // subfe[o][.]
            136 => {
                let na = self.b.ins().bnot(a);
                let cin = ca_in_fn(self);
                let (r, c, o) = self.emit_adc(na, b, Some(cin));
                (r, Some(c), o)
            }
            // adde[o][.]
            138 => {
                let cin = ca_in_fn(self);
                let (r, c, o) = self.emit_adc(a, b, Some(cin));
                (r, Some(c), o)
            }
            // subfze[o][.]
            200 => {
                let na = self.b.ins().bnot(a);
                let zero = self.b.ins().iconst(types::I32, 0);
                let cin = ca_in_fn(self);
                let (r, c, o) = self.emit_adc(na, zero, Some(cin));
                (r, Some(c), o)
            }
            // addze[o][.]
            202 => {
                let zero = self.b.ins().iconst(types::I32, 0);
                let cin = ca_in_fn(self);
                let (r, c, o) = self.emit_adc(a, zero, Some(cin));
                (r, Some(c), o)
            }
            // subfme[o][.]
            232 => {
                let na = self.b.ins().bnot(a);
                let minus_one = self.b.ins().iconst(types::I32, i64::from(0xFFFF_FFFFu32));
                let cin = ca_in_fn(self);
                let (r, c, o) = self.emit_adc(na, minus_one, Some(cin));
                (r, Some(c), o)
            }
            // addme[o][.]
            234 => {
                let minus_one = self.b.ins().iconst(types::I32, i64::from(0xFFFF_FFFFu32));
                let cin = ca_in_fn(self);
                let (r, c, o) = self.emit_adc(a, minus_one, Some(cin));
                (r, Some(c), o)
            }
            // mullw[o][.]
            235 => {
                let a64 = self.b.ins().sextend(types::I64, a);
                let b64 = self.b.ins().sextend(types::I64, b);
                let prod = self.b.ins().imul(a64, b64);
                let r = self.b.ins().ireduce(types::I32, prod);
                let r_sext = self.b.ins().sextend(types::I64, r);
                let o = self.b.ins().icmp(IntCC::NotEqual, prod, r_sext);
                (r, None, o)
            }
            // add[o][.]
            266 => {
                let (r, _, o) = self.emit_adc(a, b, None);
                (r, None, o)
            }
            // divwu[o][.]
            459 => {
                let is_zero = self.b.ins().icmp_imm_s(IntCC::Equal, b, 0);
                let ok_blk = self.b.create_block();
                let merge_blk = self.b.create_block();
                self.b.append_block_param(merge_blk, types::I32);
                self.b.append_block_param(merge_blk, types::I8);
                let zero = self.b.ins().iconst(types::I32, 0);
                let one8 = self.b.ins().iconst(types::I8, 1);
                self.b
                    .ins()
                    .brif(is_zero, merge_blk, &[zero.into(), one8.into()], ok_blk, &[]);
                self.b.switch_to_block(ok_blk);
                self.b.seal_block(ok_blk);
                let q = self.b.ins().udiv(a, b);
                let zero8 = self.b.ins().iconst(types::I8, 0);
                self.b.ins().jump(merge_blk, &[q.into(), zero8.into()]);
                self.b.switch_to_block(merge_blk);
                self.b.seal_block(merge_blk);
                let r = self.b.block_params(merge_blk)[0];
                let o = self.b.block_params(merge_blk)[1];
                (r, None, o)
            }
            // divw[o][.]
            491 => {
                let b_is_zero = self.b.ins().icmp_imm_s(IntCC::Equal, b, 0);
                let a_is_min = self
                    .b
                    .ins()
                    .icmp_imm_s(IntCC::Equal, a, i64::from(0x8000_0000u32));
                let b_is_neg1 = self
                    .b
                    .ins()
                    .icmp_imm_s(IntCC::Equal, b, i64::from(0xFFFF_FFFFu32));
                let is_min_div = self.b.ins().band(a_is_min, b_is_neg1);
                let is_ov = self.b.ins().bor(b_is_zero, is_min_div);

                let ok_blk = self.b.create_block();
                let merge_blk = self.b.create_block();
                self.b.append_block_param(merge_blk, types::I32);
                self.b.append_block_param(merge_blk, types::I8);
                let zero = self.b.ins().iconst(types::I32, 0);
                let one8 = self.b.ins().iconst(types::I8, 1);
                self.b
                    .ins()
                    .brif(is_ov, merge_blk, &[zero.into(), one8.into()], ok_blk, &[]);
                self.b.switch_to_block(ok_blk);
                self.b.seal_block(ok_blk);
                let q = self.b.ins().sdiv(a, b);
                let zero8 = self.b.ins().iconst(types::I8, 0);
                self.b.ins().jump(merge_blk, &[q.into(), zero8.into()]);
                self.b.switch_to_block(merge_blk);
                self.b.seal_block(merge_blk);
                let r = self.b.block_params(merge_blk)[0];
                let o = self.b.block_params(merge_blk)[1];
                (r, None, o)
            }
            _ => unreachable!(),
        };

        self.store_gpr(insn.rd(), res);
        if let Some(ca) = ca_out {
            self.emit_set_xer_ca(ca);
        }
        if insn.oe() {
            self.emit_set_xer_ov(ov);
        }
        if insn.rc() {
            self.emit_update_cr0(res);
        }
        false
    }
}

#[inline]
const fn rotate_mask(mb: u32, me: u32) -> u32 {
    let m_begin = 0xFFFF_FFFFu32 >> mb;
    let m_end = 0xFFFF_FFFFu32 << (31 - me);
    if mb <= me {
        m_begin & m_end
    } else {
        m_begin | m_end
    }
}
