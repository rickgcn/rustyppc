//! Compiled block cache, 64-byte line code bitmap, hotness filter, and Cranelift `JITModule` manager.

use std::collections::HashMap;

use cranelift_codegen::settings::{self, Configurable};
use cranelift_jit::{JITBuilder, JITModule};
use cranelift_module::default_libcall_names;

use crate::arena::{BumpCodeArena, DEFAULT_CODE_ARENA_BYTES};
use crate::compiler::{BlockCompiler, CompiledBlock};
use crate::context::{BlockKey, ChainSlot, EnterTrampolineFn};

/// Direct-mapped L1 block cache and hot-block table size (power of two).
const L1_ENTRIES: usize = 32_768;
const L1_MASK: usize = L1_ENTRIES - 1;

/// Default number of interpreter visits before compiling a cold basic block with Cranelift.
pub const DEFAULT_COMPILE_THRESHOLD: u16 = 256;

/// Number of 2-slot chain entries allocated per pinned arena chunk.
const SLOT_CHUNK_LEN: usize = 512;

/// High-water mark of compiled blocks before recycling the `JITModule` executable memory arena.
const MAX_COMPILED_BLOCKS: usize = 200_000;

#[derive(Clone, Copy)]
struct L1Slot {
    key: BlockKey,
    block: CompiledBlock,
    valid: bool,
}

#[derive(Clone, Copy)]
struct HotSlot {
    key: BlockKey,
    hits: u16,
}

#[derive(Clone, Copy)]
struct PageBlockEntry {
    key: BlockKey,
    start_pa: u32,
    end_pa: u32,
}

/// Computes the 64-bit mask of 64-byte lines within a single 4 KiB page touched by `[start_pa, end_pa)`.
#[inline(always)]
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

/// Manages compiled host machine code, L1/L2 lookup tables, direct chain slots, and 64-byte line SMC tracking.
pub struct BlockCache {
    module: Option<JITModule>,
    compiler: BlockCompiler,
    enter_trampoline: EnterTrampolineFn,
    l1: Box<[L1Slot]>,
    hot: Box<[HotSlot]>,
    compile_threshold: u16,
    blocks: HashMap<BlockKey, CompiledBlock>,
    page_blocks: HashMap<u32, Vec<PageBlockEntry>>,
    /// Pinned chunks of 2-slot outgoing chain tables owned until `flush_all` or `Drop`.
    slot_arena: Vec<Box<[[ChainSlot; 2]]>>,
    slot_arena_cursor: usize,
    /// Maps each compiled target `BlockKey` to incoming `ChainSlot`s patched to jump to it.
    incoming_chains: HashMap<BlockKey, Vec<*mut ChainSlot>>,
    /// One `u64` word per 4 KiB physical RAM page (1 bit per 64-byte line holding compiled code).
    code_bitmap: Vec<u64>,
    compiled_total: usize,
    arena_epoch: u64,
    compile_count: u64,
    invalidation_count: u64,
    chain_patch_count: u64,
}

// SAFETY: `BlockCache` exclusively owns its `JITModule`, `slot_arena`, and every `*mut ChainSlot`
// pointer stored inside `incoming_chains`; no pointers escape or alias across threads.
unsafe impl Send for BlockCache {}

impl BlockCache {
    /// Creates a new JIT block cache targeting the native host ISA (`x86_64` or `aarch64`).
    pub fn new(ram_bytes: usize, compile_threshold: u16) -> Result<Self, String> {
        let mut module = Self::create_module()?;
        let mut compiler = BlockCompiler::new();
        let enter_trampoline = compiler.compile_enter_trampoline(&mut module)?;
        let empty = L1Slot {
            key: BlockKey {
                phys_pc: 0,
                flags: 0,
            },
            block: CompiledBlock {
                entry: 0,
                max_insns: 0,
                chain_slots: core::ptr::null_mut(),
            },
            valid: false,
        };
        let empty_hot = HotSlot {
            key: BlockKey {
                phys_pc: u32::MAX,
                flags: u16::MAX,
            },
            hits: 0,
        };
        let pages = ram_bytes.div_ceil(4096).max(1);
        Ok(Self {
            module: Some(module),
            compiler,
            enter_trampoline,
            l1: vec![empty; L1_ENTRIES].into_boxed_slice(),
            hot: vec![empty_hot; L1_ENTRIES].into_boxed_slice(),
            compile_threshold: compile_threshold.max(1),
            blocks: HashMap::with_capacity(2048),
            page_blocks: HashMap::with_capacity(512),
            slot_arena: Vec::with_capacity(16),
            slot_arena_cursor: SLOT_CHUNK_LEN,
            incoming_chains: HashMap::with_capacity(2048),
            code_bitmap: vec![0u64; pages],
            compiled_total: 0,
            arena_epoch: 0,
            compile_count: 0,
            invalidation_count: 0,
            chain_patch_count: 0,
        })
    }

    /// Monotonically incremented every time the executable arena and `ChainSlot`s are recycled.
    #[inline(always)]
    pub const fn arena_epoch(&self) -> u64 {
        self.arena_epoch
    }

    /// Returns the compiled host-C-ABI entry trampoline for invoking `CallConv::Tail` blocks.
    #[inline(always)]
    pub const fn enter_trampoline(&self) -> EnterTrampolineFn {
        self.enter_trampoline
    }

    fn create_module() -> Result<JITModule, String> {
        let mut flag_builder = settings::builder();
        flag_builder
            .set("opt_level", "none")
            .map_err(|e| format!("cranelift opt_level failed: {e}"))?;
        flag_builder
            .set("regalloc_algorithm", "single_pass")
            .map_err(|e| format!("cranelift regalloc_algorithm failed: {e}"))?;
        flag_builder
            .set("unwind_info", "false")
            .map_err(|e| format!("cranelift unwind_info failed: {e}"))?;
        flag_builder
            .set("enable_alias_analysis", "false")
            .map_err(|e| format!("cranelift enable_alias_analysis failed: {e}"))?;
        flag_builder
            .set("enable_licm", "false")
            .map_err(|e| format!("cranelift enable_licm failed: {e}"))?;
        #[cfg(not(debug_assertions))]
        flag_builder
            .set("enable_verifier", "false")
            .map_err(|e| format!("cranelift enable_verifier failed: {e}"))?;
        flag_builder
            .set("preserve_frame_pointers", "true")
            .map_err(|e| format!("cranelift preserve_frame_pointers failed: {e}"))?;
        flag_builder
            .set("use_colocated_libcalls", "false")
            .map_err(|e| format!("cranelift flag failed: {e}"))?;
        let isa_builder =
            cranelift_native::builder().map_err(|e| format!("host ISA unsupported: {e}"))?;
        let isa = isa_builder
            .finish(settings::Flags::new(flag_builder))
            .map_err(|e| format!("ISA finish failed: {e}"))?;
        let arena = BumpCodeArena::new(DEFAULT_CODE_ARENA_BYTES)
            .map_err(|e| format!("allocate JIT code arena failed: {e}"))?;
        let mut builder = JITBuilder::with_isa(isa, default_libcall_names());
        builder.memory_provider(Box::new(arena));
        Ok(JITModule::new(builder))
    }

    #[inline(always)]
    fn l1_index(key: BlockKey) -> usize {
        let h = (key.phys_pc >> 2) ^ (key.phys_pc >> 17) ^ (u32::from(key.flags) << 11);
        (h as usize) & L1_MASK
    }

    /// Looks up a compiled block in the L1 direct-mapped cache or L2 hash map.
    #[inline(always)]
    pub fn get(&mut self, key: BlockKey) -> Option<CompiledBlock> {
        let idx = Self::l1_index(key);
        let slot = self.l1[idx];
        if slot.valid && slot.key == key {
            return Some(slot.block);
        }
        let block = *self.blocks.get(&key)?;
        self.l1[idx] = L1Slot {
            key,
            block,
            valid: true,
        };
        Some(block)
    }

    /// Records a cache miss for `key` and returns `true` when it reaches the compilation threshold.
    #[inline(always)]
    pub fn record_miss_and_should_compile(&mut self, key: BlockKey) -> bool {
        if self.compile_threshold <= 1 {
            return true;
        }
        let idx = Self::l1_index(key);
        let slot = &mut self.hot[idx];
        if slot.key == key {
            let next = slot.hits.saturating_add(1);
            slot.hits = next;
            next >= self.compile_threshold
        } else {
            slot.key = key;
            slot.hits = 1;
            false
        }
    }

    fn alloc_chain_slots(&mut self) -> *mut [ChainSlot; 2] {
        if self.slot_arena_cursor >= SLOT_CHUNK_LEN {
            self.slot_arena
                .push(vec![[ChainSlot::default(); 2]; SLOT_CHUNK_LEN].into_boxed_slice());
            self.slot_arena_cursor = 0;
        }
        let chunk = self
            .slot_arena
            .last_mut()
            .expect("slot arena chunk just allocated");
        let idx = self.slot_arena_cursor;
        self.slot_arena_cursor += 1;
        &mut chunk[idx]
    }

    /// Compiles and inserts a basic block for `key`, recycling the executable arena if needed.
    pub fn compile_and_insert(
        &mut self,
        key: BlockKey,
        words: &[u32],
        is_ram_page: bool,
    ) -> Result<CompiledBlock, String> {
        if self.compiled_total >= MAX_COMPILED_BLOCKS {
            self.flush_all()?;
        }
        let mut slots_ptr = self.alloc_chain_slots();

        let compiled = match self
            .module
            .as_mut()
            .ok_or_else(|| "JITModule missing".to_owned())
            .and_then(|m| self.compiler.compile(m, key, words, slots_ptr))
        {
            Ok(blk) => blk,
            Err(_) => {
                // Contiguous RWX code arena reached capacity: recycle and retry once.
                self.flush_all()?;
                slots_ptr = self.alloc_chain_slots();
                let module = self
                    .module
                    .as_mut()
                    .ok_or_else(|| "JITModule missing".to_owned())?;
                self.compiler.compile(module, key, words, slots_ptr)?
            }
        };

        self.blocks.insert(key, compiled);
        let idx = Self::l1_index(key);
        self.l1[idx] = L1Slot {
            key,
            block: compiled,
            valid: true,
        };

        if is_ram_page {
            let start_pa = key.phys_pc;
            let end_pa = start_pa.saturating_add(compiled.max_insns * 4);
            let page = start_pa >> 12;
            let mask = page_line_mask(start_pa, end_pa);
            self.or_code_page_mask(page, mask);
            self.page_blocks
                .entry(page)
                .or_default()
                .push(PageBlockEntry {
                    key,
                    start_pa,
                    end_pa,
                });
        }

        self.compiled_total += 1;
        self.compile_count += 1;
        Ok(compiled)
    }

    /// Returns `(ptr, page_count)` for the 64-byte line bitmap (1 `u64` word per 4 KiB page).
    #[inline(always)]
    pub fn code_bitmap_raw(&self) -> (*const u64, u64) {
        (self.code_bitmap.as_ptr(), self.code_bitmap.len() as u64)
    }

    #[inline]
    fn or_code_page_mask(&mut self, page: u32, mask: u64) {
        let idx = page as usize;
        if idx >= self.code_bitmap.len() {
            self.code_bitmap.resize(idx + 1, 0);
        }
        self.code_bitmap[idx] |= mask;
    }

    /// Patches an unchained outgoing [`ChainSlot`] to tail-call directly into `target`.
    ///
    /// # Safety
    ///
    /// `slot` must point to a live [`ChainSlot`] allocated in `self.slot_arena` for the current
    /// `JITModule` generation.
    pub unsafe fn patch_chain(
        &mut self,
        slot: *mut ChainSlot,
        target_key: BlockKey,
        target: CompiledBlock,
    ) {
        if slot.is_null() {
            return;
        }
        // SAFETY: Caller guarantees `slot` points to a live pinned `ChainSlot` in `self.slot_arena`.
        let slot_ref = unsafe { &mut *slot };
        if slot_ref.target_entry != 0 {
            return;
        }
        slot_ref.target_entry = target.entry;
        slot_ref.target_max_insns = target.max_insns;
        slot_ref.target_start_pa = target_key.phys_pc;
        slot_ref.target_end_pa = target_key.phys_pc.saturating_add(target.max_insns * 4);
        let incoming = self.incoming_chains.entry(target_key).or_default();
        if !incoming.contains(&slot) {
            incoming.push(slot);
        }
        self.chain_patch_count += 1;
    }

    fn unlink_key(&mut self, key: BlockKey) {
        if let Some(slots) = self.incoming_chains.remove(&key) {
            for slot in slots {
                // SAFETY: Every pointer in `incoming_chains` lives in `self.slot_arena` until `flush_all`.
                unsafe {
                    (*slot).target_entry = 0;
                }
            }
        }
    }

    /// Invalidates only compiled blocks overlapping the written physical range `[start_pa, start_pa + byte_len)`.
    pub fn invalidate_range(&mut self, start_pa: u32, byte_len: u32) {
        if byte_len == 0 {
            return;
        }
        let end_pa = start_pa.saturating_add(byte_len);
        let first_page = start_pa >> 12;
        let last_page = (end_pa - 1) >> 12;

        let mut removed_keys = Vec::new();
        for page in first_page..=last_page {
            let page_base = page << 12;
            let page_end = page_base.saturating_add(4096);
            let seg_start = start_pa.max(page_base);
            let seg_end = end_pa.min(page_end);

            let idx = page as usize;
            let cur_mask = self.code_bitmap.get(idx).copied().unwrap_or(0);
            if (cur_mask & page_line_mask(seg_start, seg_end)) == 0 {
                continue;
            }

            removed_keys.clear();
            let mut new_mask = 0u64;
            let mut empty_page = false;

            if let Some(entries) = self.page_blocks.get_mut(&page) {
                entries.retain(|e| {
                    let overlaps = e.start_pa < seg_end && seg_start < e.end_pa;
                    if overlaps {
                        self.blocks.remove(&e.key);
                        let l1_idx = Self::l1_index(e.key);
                        if self.l1[l1_idx].valid && self.l1[l1_idx].key == e.key {
                            self.l1[l1_idx].valid = false;
                        }
                        removed_keys.push(e.key);
                        false
                    } else {
                        new_mask |= page_line_mask(e.start_pa, e.end_pa);
                        true
                    }
                });
                empty_page = entries.is_empty();
            }

            if empty_page {
                self.page_blocks.remove(&page);
            }
            if let Some(slot) = self.code_bitmap.get_mut(idx) {
                *slot = new_mask;
            }
            if !removed_keys.is_empty() {
                for &k in &removed_keys {
                    self.unlink_key(k);
                }
                self.invalidation_count += 1;
            }
        }
    }

    /// Invalidates every compiled block residing in physical 4 KiB page `page` (used for DMA writes).
    pub fn invalidate_page(&mut self, page: u32) {
        if let Some(slot) = self.code_bitmap.get_mut(page as usize) {
            *slot = 0;
        }
        let Some(entries) = self.page_blocks.remove(&page) else {
            return;
        };
        for entry in entries {
            self.blocks.remove(&entry.key);
            let idx = Self::l1_index(entry.key);
            if self.l1[idx].valid && self.l1[idx].key == entry.key {
                self.l1[idx].valid = false;
            }
            self.unlink_key(entry.key);
        }
        self.invalidation_count += 1;
    }

    /// Discards all compiled blocks and frees executable code memory, recreating a fresh arena.
    pub fn flush_all(&mut self) -> Result<(), String> {
        for slot in self.l1.iter_mut() {
            slot.valid = false;
        }
        for slot in self.hot.iter_mut() {
            slot.hits = 0;
        }
        self.blocks.clear();
        self.page_blocks.clear();
        self.incoming_chains.clear();
        self.code_bitmap.fill(0);
        self.compiled_total = 0;
        if let Some(old) = self.module.take() {
            // SAFETY: No compiled block from `old` is currently executing on any thread because
            // `BlockCache` is uniquely borrowed (`&mut self`) on the single VM worker thread.
            unsafe {
                old.free_memory();
            }
        }
        // Free chain slots only AFTER `old.free_memory()` so compiled code can never dereference them.
        self.slot_arena.clear();
        self.slot_arena_cursor = SLOT_CHUNK_LEN;
        let mut module = Self::create_module()?;
        self.enter_trampoline = self.compiler.compile_enter_trampoline(&mut module)?;
        self.module = Some(module);
        self.arena_epoch = self.arena_epoch.wrapping_add(1);
        self.invalidation_count += 1;
        Ok(())
    }

    /// Total number of blocks compiled since creation (for diagnostics and tests).
    pub const fn compile_count(&self) -> u64 {
        self.compile_count
    }

    /// Total number of page or full-cache invalidations since creation.
    pub const fn invalidation_count(&self) -> u64 {
        self.invalidation_count
    }

    /// Total number of direct block-to-block chain edges patched since creation.
    pub const fn chain_patch_count(&self) -> u64 {
        self.chain_patch_count
    }
}

impl Drop for BlockCache {
    fn drop(&mut self) {
        if let Some(module) = self.module.take() {
            // SAFETY: `BlockCache` owns the `JITModule` exclusively and no compiled code is active.
            unsafe {
                module.free_memory();
            }
        }
    }
}
