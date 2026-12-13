//! Direct-mapped software TLB for 32-bit `PowerPC` address translation (`MPCFPE32B §7`).
//!
//! Caches successful 4 KiB translations returned by [`crate::ppc::mmu::translate`] in separate
//! instruction-fetch, data-load, and data-store tables so `R`/`C` page-table updates and
//! read/write permissions remain architecturally exact. Entries encode `MSR[PR]` in the tag so
//! kernel/user privilege transitions never require a flush. This cache is non-architectural and
//! is cleared on hard reset, mutable state access, and snapshot load.

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::{BusResult, MemoryBus};

use crate::ppc::exception::msr;
use crate::ppc::mmu::{self, AccessKind, TranslateError, Translation, Wimg};
use crate::ppc::profile::Ppc32Profile;
use crate::ppc::state::Ppc32State;

pub const TLB_ENTRIES: usize = 1024;
pub const TLB_INDEX_MASK: usize = TLB_ENTRIES - 1;
const PAGE_OFFSET_MASK: u32 = 0x0FFF;
const PAGE_BASE_MASK: u32 = !PAGE_OFFSET_MASK;
pub const TAG_VALID: u32 = 1;
pub const TAG_USER: u32 = 1 << 1;
const DABR_ENABLE_MASK: u32 = 0b11;
pub const NO_DCBZ_LINE: u32 = u32::MAX;
const CACHE_LINE_MASK: u32 = !31;

/// One direct-mapped 4 KiB software TLB entry with stable C layout for JIT fast-path lookups.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct TlbEntry {
    /// `(ea & !0xFFF) | TAG_VALID | (PR ? TAG_USER : 0)`; `0` denotes an invalid slot.
    pub tag: u32,
    /// `(pa & !0xFFF) | (wimg.0 as u32)`.
    pub pa_and_wimg: u32,
}

/// Software translation cache split by access kind (`Fetch`, `Load`, `Store`), together with a
/// single write-back `dcbz` line buffer for coalescing `dcbz -> stmw -> dcbst` bursts.
#[repr(C)]
#[derive(Clone)]
pub struct SoftTlb {
    pub itlb: [TlbEntry; TLB_ENTRIES],
    pub dtlb_r: [TlbEntry; TLB_ENTRIES],
    pub dtlb_w: [TlbEntry; TLB_ENTRIES],
    pub dcbz_base_pa: u32,
    pub dcbz_bytes: [u8; 32],
}

impl Default for SoftTlb {
    fn default() -> Self {
        Self::new()
    }
}

impl SoftTlb {
    pub const fn new() -> Self {
        let empty = TlbEntry {
            tag: 0,
            pa_and_wimg: 0,
        };
        Self {
            itlb: [empty; TLB_ENTRIES],
            dtlb_r: [empty; TLB_ENTRIES],
            dtlb_w: [empty; TLB_ENTRIES],
            dcbz_base_pa: NO_DCBZ_LINE,
            dcbz_bytes: [0; 32],
        }
    }

    /// Discards any pending `dcbz` write-back line (used on hard reset and snapshot load).
    #[inline]
    pub fn reset_dcbz(&mut self) {
        self.dcbz_base_pa = NO_DCBZ_LINE;
    }

    #[inline(always)]
    pub const fn has_pending_dcbz(&self) -> bool {
        self.dcbz_base_pa != NO_DCBZ_LINE
    }

    /// Allocates a zeroed 32-byte write-back cache line at `base_pa`, flushing any previously
    /// buffered line at a different physical address first.
    pub fn alloc_dcbz_line<B: MemoryBus>(&mut self, base_pa: u32, bus: &mut B) -> BusResult<()> {
        let aligned = base_pa & CACHE_LINE_MASK;
        if self.dcbz_base_pa != NO_DCBZ_LINE && self.dcbz_base_pa != aligned {
            self.flush_dcbz_line(bus)?;
        }
        self.dcbz_base_pa = aligned;
        self.dcbz_bytes = [0; 32];
        Ok(())
    }

    /// Writes back the pending `dcbz` line as eight sequential big-endian `u32` stores and clears
    /// the buffer.
    pub fn flush_dcbz_line<B: MemoryBus>(&mut self, bus: &mut B) -> BusResult<()> {
        if self.dcbz_base_pa == NO_DCBZ_LINE {
            return Ok(());
        }
        let base = self.dcbz_base_pa;
        let bytes = self.dcbz_bytes;
        self.dcbz_base_pa = NO_DCBZ_LINE;
        for (idx, chunk) in bytes.as_chunks::<4>().0.iter().enumerate() {
            let word = u32::from_be_bytes(*chunk);
            let pa = PhysAddr::from_u32(base.wrapping_add((idx as u32) * 4));
            bus.write_u32(pa, word)?;
        }
        Ok(())
    }

    /// Flushes the pending `dcbz` line if `pa` targets the buffered 32-byte cache line.
    #[inline]
    pub fn flush_dcbz_if_match<B: MemoryBus>(&mut self, pa: u32, bus: &mut B) -> BusResult<()> {
        if self.dcbz_base_pa == (pa & CACHE_LINE_MASK) {
            return self.flush_dcbz_line(bus);
        }
        Ok(())
    }

    /// Discards the pending `dcbz` line without writing back if `pa` targets it (`dcbi`).
    #[inline]
    pub fn discard_dcbz_if_match(&mut self, pa: u32) {
        if self.dcbz_base_pa == (pa & CACHE_LINE_MASK) {
            self.dcbz_base_pa = NO_DCBZ_LINE;
        }
    }

    /// Attempts to satisfy a store to `pa` inside the buffered `dcbz` cache line.
    #[inline(always)]
    pub fn try_write_dcbz(&mut self, pa: u32, data: &[u8]) -> bool {
        if self.dcbz_base_pa == NO_DCBZ_LINE {
            return false;
        }
        let off = pa.wrapping_sub(self.dcbz_base_pa) as usize;
        if off + data.len() <= 32 {
            self.dcbz_bytes[off..off + data.len()].copy_from_slice(data);
            return true;
        }
        false
    }

    /// Attempts to satisfy a load from `pa` inside the buffered `dcbz` cache line.
    #[inline(always)]
    pub fn try_read_dcbz(&self, pa: u32, out: &mut [u8]) -> bool {
        if self.dcbz_base_pa == NO_DCBZ_LINE {
            return false;
        }
        let off = pa.wrapping_sub(self.dcbz_base_pa) as usize;
        if off + out.len() <= 32 {
            out.copy_from_slice(&self.dcbz_bytes[off..off + out.len()]);
            return true;
        }
        false
    }

    /// Invalidates any cached instruction and data entries for the 4 KiB page containing `ea`
    /// (`tlbie`, `MPCFPE32B §7.5.3`).
    #[inline]
    pub fn invalidate_page(&mut self, ea: u32) {
        let idx = page_index(ea);
        self.itlb[idx].tag = 0;
        self.dtlb_r[idx].tag = 0;
        self.dtlb_w[idx].tag = 0;
    }

    /// Invalidates all cached instruction and data entries whose effective address falls within
    /// 256 MiB segment `sr_idx` (`0..16`), used by `mtsr` and `mtsrin`.
    pub fn invalidate_segment(&mut self, sr_idx: usize) {
        let seg_prefix = (sr_idx as u32) << 28;
        for table in [&mut self.itlb, &mut self.dtlb_r, &mut self.dtlb_w] {
            for entry in table.iter_mut() {
                if (entry.tag & 0xF000_0000) == seg_prefix {
                    entry.tag = 0;
                }
            }
        }
    }

    /// Clears all instruction and data translation entries.
    ///
    /// Must be called after mutating `SDR1` or any `IBAT`/`DBAT` register, as well as on reset and
    /// snapshot load.
    pub fn invalidate_all(&mut self) {
        let empty = TlbEntry::default();
        self.itlb.fill(empty);
        self.dtlb_r.fill(empty);
        self.dtlb_w.fill(empty);
    }

    /// Translates `ea` for instruction fetch, bypassing the cache when `MSR[IR] = 0`.
    #[inline(always)]
    pub fn translate_fetch<B: MemoryBus>(
        &mut self,
        state: &Ppc32State,
        profile: &Ppc32Profile,
        ea: u32,
        bus: &mut B,
    ) -> Result<PhysAddr, TranslateError> {
        if (state.msr & msr::IR) == 0 {
            return Ok(PhysAddr::from_u32(ea));
        }
        let idx = page_index(ea);
        let tag = make_tag(ea, state.msr);
        let entry = self.itlb[idx];
        if entry.tag == tag {
            return Ok(PhysAddr::from_u32(
                (entry.pa_and_wimg & PAGE_BASE_MASK) | (ea & PAGE_OFFSET_MASK),
            ));
        }
        self.fill_fetch(state, profile, ea, idx, tag, bus)
    }

    /// Translates `ea` for a data load, bypassing the cache when `DABR` is active or `MSR[DR] = 0`.
    #[inline(always)]
    pub fn translate_load<B: MemoryBus>(
        &mut self,
        state: &Ppc32State,
        profile: &Ppc32Profile,
        ea: u32,
        bus: &mut B,
    ) -> Result<PhysAddr, TranslateError> {
        if (state.dabr & DABR_ENABLE_MASK) != 0 {
            return mmu::translate(state, profile, ea, AccessKind::Load, bus).map(|tr| tr.phys);
        }
        if (state.msr & msr::DR) == 0 {
            return Ok(PhysAddr::from_u32(ea));
        }
        let idx = page_index(ea);
        let tag = make_tag(ea, state.msr);
        let entry = self.dtlb_r[idx];
        if entry.tag == tag {
            return Ok(PhysAddr::from_u32(
                (entry.pa_and_wimg & PAGE_BASE_MASK) | (ea & PAGE_OFFSET_MASK),
            ));
        }
        self.fill_load(state, profile, ea, idx, tag, bus)
    }

    /// Translates `ea` for a data store, bypassing the cache when `DABR` is active or `MSR[DR] = 0`.
    ///
    /// Returns the full [`Translation`] including [`Wimg`] attributes required by `dcbz`.
    #[inline(always)]
    pub fn translate_store<B: MemoryBus>(
        &mut self,
        state: &Ppc32State,
        profile: &Ppc32Profile,
        ea: u32,
        bus: &mut B,
    ) -> Result<Translation, TranslateError> {
        if (state.dabr & DABR_ENABLE_MASK) != 0 {
            return mmu::translate(state, profile, ea, AccessKind::Store, bus);
        }
        if (state.msr & msr::DR) == 0 {
            return Ok(Translation {
                phys: PhysAddr::from_u32(ea),
                wimg: Wimg::REAL_MODE,
            });
        }
        let idx = page_index(ea);
        let tag = make_tag(ea, state.msr);
        let entry = self.dtlb_w[idx];
        if entry.tag == tag {
            return Ok(Translation {
                phys: PhysAddr::from_u32(
                    (entry.pa_and_wimg & PAGE_BASE_MASK) | (ea & PAGE_OFFSET_MASK),
                ),
                wimg: Wimg((entry.pa_and_wimg & 0xF) as u8),
            });
        }
        self.fill_store(state, profile, ea, idx, tag, bus)
    }

    #[cold]
    #[inline(never)]
    fn fill_fetch<B: MemoryBus>(
        &mut self,
        state: &Ppc32State,
        profile: &Ppc32Profile,
        ea: u32,
        idx: usize,
        tag: u32,
        bus: &mut B,
    ) -> Result<PhysAddr, TranslateError> {
        let tr = mmu::translate(state, profile, ea, AccessKind::Fetch, bus)?;
        self.itlb[idx] = TlbEntry {
            tag,
            pa_and_wimg: (tr.phys.as_u32() & PAGE_BASE_MASK) | u32::from(tr.wimg.0 & 0xF),
        };
        Ok(tr.phys)
    }

    #[cold]
    #[inline(never)]
    fn fill_load<B: MemoryBus>(
        &mut self,
        state: &Ppc32State,
        profile: &Ppc32Profile,
        ea: u32,
        idx: usize,
        tag: u32,
        bus: &mut B,
    ) -> Result<PhysAddr, TranslateError> {
        let tr = mmu::translate(state, profile, ea, AccessKind::Load, bus)?;
        self.dtlb_r[idx] = TlbEntry {
            tag,
            pa_and_wimg: (tr.phys.as_u32() & PAGE_BASE_MASK) | u32::from(tr.wimg.0 & 0xF),
        };
        Ok(tr.phys)
    }

    #[cold]
    #[inline(never)]
    fn fill_store<B: MemoryBus>(
        &mut self,
        state: &Ppc32State,
        profile: &Ppc32Profile,
        ea: u32,
        idx: usize,
        tag: u32,
        bus: &mut B,
    ) -> Result<Translation, TranslateError> {
        let tr = mmu::translate(state, profile, ea, AccessKind::Store, bus)?;
        self.dtlb_w[idx] = TlbEntry {
            tag,
            pa_and_wimg: (tr.phys.as_u32() & PAGE_BASE_MASK) | u32::from(tr.wimg.0 & 0xF),
        };
        Ok(tr)
    }
}

#[inline(always)]
const fn page_index(ea: u32) -> usize {
    ((ea >> 12) as usize) & TLB_INDEX_MASK
}

#[inline(always)]
const fn make_tag(ea: u32, msr_val: u32) -> u32 {
    let pr = if (msr_val & msr::PR) != 0 {
        TAG_USER
    } else {
        0
    };
    (ea & PAGE_BASE_MASK) | TAG_VALID | pr
}

#[cfg(test)]
mod tests {
    use rustyppc_core::addr::PhysAddr;
    use rustyppc_core::bus::{BusFault, BusResult, MemoryBus};

    use super::*;
    use crate::ppc::exception::Exception;
    use crate::ppc::mmu::dsisr;
    use crate::ppc::mpc750;
    use crate::ppc::state::BatPair;

    struct CountingBus {
        mem: Vec<u8>,
        reads: usize,
    }

    impl CountingBus {
        fn new(size: usize) -> Self {
            Self {
                mem: vec![0; size],
                reads: 0,
            }
        }
    }

    impl MemoryBus for CountingBus {
        fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8> {
            self.reads += 1;
            self.mem
                .get(addr.as_u32() as usize)
                .copied()
                .ok_or(BusFault::Unmapped)
        }
        fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16> {
            self.reads += 1;
            let off = addr.as_u32() as usize;
            let s = self.mem.get(off..off + 2).ok_or(BusFault::Unmapped)?;
            Ok(u16::from_be_bytes([s[0], s[1]]))
        }
        fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
            self.reads += 1;
            let off = addr.as_u32() as usize;
            let s = self.mem.get(off..off + 4).ok_or(BusFault::Unmapped)?;
            Ok(u32::from_be_bytes([s[0], s[1], s[2], s[3]]))
        }
        fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64> {
            self.reads += 1;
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

    fn write_pte(
        bus: &mut CountingBus,
        sdr1: u32,
        vsid: u32,
        ea: u32,
        rpn_pa: u32,
        wimg: u8,
        pp: u32,
    ) -> PhysAddr {
        let page_index = (ea >> 12) & 0xFFFF;
        let api = (ea >> 22) & 0x3F;
        let h1 = (vsid & 0x7_FFFF) ^ page_index;
        let htaborg = sdr1 & 0xFFFF_0000;
        let htabmask = sdr1 & 0x01FF;
        let pteg_pa = htaborg | (((h1 >> 10) & htabmask) << 16) | ((h1 & 0x3FF) << 6);
        let pte0 = 0x8000_0000 | (vsid << 7) | api;
        let pte1 = (rpn_pa & 0xFFFF_F000) | (u32::from(wimg & 0xF) << 3) | (pp & 0x3);
        bus.write_u32(PhysAddr::from_u32(pteg_pa), pte0).unwrap();
        let pte1_pa = PhysAddr::from_u32(pteg_pa + 4);
        bus.write_u32(pte1_pa, pte1).unwrap();
        pte1_pa
    }

    #[test]
    fn htab_hit_caches_separately_by_access_kind_and_preserves_rc_and_tlbie() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        state.msr = msr::IR | msr::DR;
        state.sdr1 = 0x0001_0000;
        let vsid = 0x0000_1234;
        state.sr[2] = vsid;
        let mut bus = CountingBus::new(0x0003_0000);
        let mut tlb = SoftTlb::new();

        let ea = 0x2000_5123;
        let pte1_pa = write_pte(&mut bus, state.sdr1, vsid, ea, 0x0040_1000, 0b0010, 0b10);

        // First load misses -> walks HTAB, sets R=1 only.
        assert_eq!(
            tlb.translate_load(&state, &mpc750::PROFILE, ea, &mut bus),
            Ok(PhysAddr::from_u32(0x0040_1123))
        );
        assert!(bus.reads > 0);
        assert_eq!(bus.read_u32(pte1_pa).unwrap() & 0x0180, 0x0100);

        // Second load to same page hits TLB with zero bus reads.
        bus.reads = 0;
        assert_eq!(
            tlb.translate_load(&state, &mpc750::PROFILE, 0x2000_5ABC, &mut bus),
            Ok(PhysAddr::from_u32(0x0040_1ABC))
        );
        assert_eq!(bus.reads, 0);

        // Store on same page misses dtlb_w -> walks HTAB and sets C=1.
        let store_tr = tlb
            .translate_store(&state, &mpc750::PROFILE, ea, &mut bus)
            .unwrap();
        assert_eq!(store_tr.phys, PhysAddr::from_u32(0x0040_1123));
        assert_eq!(store_tr.wimg, Wimg(0b0010));
        assert!(bus.reads > 0);
        assert_eq!(bus.read_u32(pte1_pa).unwrap() & 0x0180, 0x0180);

        // Second store hits dtlb_w with zero bus reads.
        bus.reads = 0;
        let store_tr2 = tlb
            .translate_store(&state, &mpc750::PROFILE, 0x2000_5004, &mut bus)
            .unwrap();
        assert_eq!(store_tr2.phys, PhysAddr::from_u32(0x0040_1004));
        assert_eq!(store_tr2.wimg, Wimg(0b0010));
        assert_eq!(bus.reads, 0);

        // Update PTE in memory to new PA, then invalidate_page -> reloads updated mapping.
        write_pte(&mut bus, state.sdr1, vsid, ea, 0x0070_9000, 0b0010, 0b10);
        tlb.invalidate_page(ea);
        assert_eq!(
            tlb.translate_load(&state, &mpc750::PROFILE, ea, &mut bus),
            Ok(PhysAddr::from_u32(0x0070_9123))
        );
    }

    #[test]
    fn privilege_mode_and_real_mode_switch_without_flush_and_dabr_bypasses() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        state.msr = msr::IR | msr::DR;
        // DBAT0: supervisor-only RW (Vs=1, Vp=0, PP=10).
        state.dbat[0] = BatPair {
            upper: 0x1000_0000 | 0b10,
            lower: 0x0050_0000 | (0b0010 << 3) | 0b10,
        };
        let mut bus = CountingBus::new(0x0002_0000);
        let mut tlb = SoftTlb::new();

        // Fill supervisor dtlb_r.
        assert_eq!(
            tlb.translate_load(&state, &mpc750::PROFILE, 0x1000_0040, &mut bus),
            Ok(PhysAddr::from_u32(0x0050_0040))
        );

        // Real mode (DR=0) bypasses TLB without flushing.
        state.msr &= !msr::DR;
        assert_eq!(
            tlb.translate_load(&state, &mpc750::PROFILE, 0x1000_0040, &mut bus),
            Ok(PhysAddr::from_u32(0x1000_0040))
        );

        // Switching to user mode (PR=1, DR=1) must NOT hit supervisor entry.
        state.msr = msr::IR | msr::DR | msr::PR;
        state.sdr1 = 0x0001_0000;
        let user_err = tlb.translate_load(&state, &mpc750::PROFILE, 0x1000_0040, &mut bus);
        assert!(matches!(
            user_err,
            Err(TranslateError::Exception(Exception::Dsi {
                dsisr: dsisr::NOT_FOUND,
                ..
            }))
        ));

        // Returning to supervisor mode hits the still-cached entry.
        state.msr = msr::IR | msr::DR;
        bus.reads = 0;
        assert_eq!(
            tlb.translate_load(&state, &mpc750::PROFILE, 0x1000_0040, &mut bus),
            Ok(PhysAddr::from_u32(0x0050_0040))
        );
        assert_eq!(bus.reads, 0);

        // Enabling DABR bypasses the cached TLB entry and fires DSI(DABR_MATCH).
        state.dabr = 0x1000_0040 | 0b101; // BT=1, DR=1
        assert_eq!(
            tlb.translate_load(&state, &mpc750::PROFILE, 0x1000_0044, &mut bus),
            Err(TranslateError::Exception(Exception::Dsi {
                dar: 0x1000_0044,
                dsisr: dsisr::DABR_MATCH,
            }))
        );
    }

    #[test]
    fn cpu_step_invalidates_tlb_on_tlbie_mtsr_and_bat_mtspr() {
        use rustyppc_core::irq::{CpuId, InterruptController, IrqId};
        use rustyppc_core::snapshot::{
            SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
        };

        use crate::cpu::StepStatus;
        use crate::ppc::Ppc32Cpu;
        use crate::ppc::spr;

        struct NoIrq;
        impl Snapshotable for NoIrq {
            fn snapshot_id(&self) -> &'static str {
                "test.no_irq"
            }
            fn save_state(&self, _: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
                Ok(())
            }
            fn load_state(&mut self, _: u32, _: &mut dyn SnapshotReader) -> SnapshotResult<()> {
                Ok(())
            }
        }
        impl InterruptController for NoIrq {
            fn is_pending_for(&self, _: CpuId) -> bool {
                false
            }
            fn acknowledge(&mut self, _: CpuId) -> Option<IrqId> {
                None
            }
            fn reset(&mut self, _: bool) {}
        }

        let enc_spr = |spr_num: u16| -> u32 {
            let lo = u32::from(spr_num & 0x1F);
            let hi = u32::from((spr_num >> 5) & 0x1F);
            (lo << 5) | hi
        };

        let mut bus = CountingBus::new(0x0006_0000);
        // Physical page 0x0002_0000 holds 0x1111_2222; 0x0002_1000 holds 0x3333_4444.
        bus.write_u32(PhysAddr::from_u32(0x0002_0000), 0x1111_2222)
            .unwrap();
        bus.write_u32(PhysAddr::from_u32(0x0002_1000), 0x3333_4444)
            .unwrap();
        // Physical block 0x0004_0000 (128 KiB aligned) holds 0x5555_6666 (alternate DBAT0 target).
        bus.write_u32(PhysAddr::from_u32(0x0004_0000), 0x5555_6666)
            .unwrap();

        // Program at PA 0x0000_1000 (executed with IR=0, DR=1):
        //   0: lwz   r4, 0(r3)          ; load via HTAB (fills dtlb_r)
        //   4: tlbie r3                 ; invalidate EA in r3
        //   8: lwz   r5, 0(r3)          ; reload after PTE update -> 0x3333_4444
        //  12: mtspr DBAT0U, r6         ; map EA 0x3000_0000 -> PA 0x0002_0000
        //  16: mtspr DBAT0L, r7
        //  20: lwz   r8, 0(r9)          ; load 0x3000_0000 -> 0x1111_2222 (fills dtlb_r)
        //  24: mtspr DBAT0L, r10        ; remap DBAT0 -> PA 0x0002_2000 (invalidates TLB)
        //  28: lwz   r11, 0(r9)         ; reload 0x3000_0000 -> 0x5555_6666
        let prog: [u32; 8] = [
            (32 << 26) | (4 << 21) | (3 << 16),
            (31 << 26) | (3 << 11) | (306 << 1),
            (32 << 26) | (5 << 21) | (3 << 16),
            (31 << 26) | (6 << 21) | (enc_spr(spr::id::DBAT0U) << 11) | (467 << 1),
            (31 << 26) | (7 << 21) | (enc_spr(spr::id::DBAT0U + 1) << 11) | (467 << 1),
            (32 << 26) | (8 << 21) | (9 << 16),
            (31 << 26) | (10 << 21) | (enc_spr(spr::id::DBAT0U + 1) << 11) | (467 << 1),
            (32 << 26) | (11 << 21) | (9 << 16),
        ];
        for (i, w) in prog.iter().enumerate() {
            bus.write_u32(PhysAddr::from_u32(0x1000 + (i as u32) * 4), *w)
                .unwrap();
        }

        let sdr1 = 0x0001_0000;
        let vsid = 0x42;
        let ea = 0x2000_0000;
        write_pte(&mut bus, sdr1, vsid, ea, 0x0002_0000, 0b0010, 0b10);

        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        {
            let st = cpu.state_mut();
            st.pc = 0x1000;
            st.msr = msr::DR;
            st.sdr1 = sdr1;
            st.sr[2] = vsid;
            st.gpr[3] = ea;
            st.gpr[6] = 0x3000_0000 | 0b10; // DBAT0U: 128 KiB, Vs=1
            st.gpr[7] = 0x0002_0000 | (0b0010 << 3) | 0b10;
            st.gpr[9] = 0x3000_0000;
            st.gpr[10] = 0x0004_0000 | (0b0010 << 3) | 0b10;
        }
        let irq = NoIrq;

        // Step 0: lwz r4, 0(r3)
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().gpr[4], 0x1111_2222);

        // Rewrite PTE in memory before tlbie executes.
        write_pte(&mut bus, sdr1, vsid, ea, 0x0002_1000, 0b0010, 0b10);

        // Steps 1..=7: tlbie, lwz r5, mtspr DBAT0U/L, lwz r8, mtspr DBAT0L, lwz r11.
        for _ in 0..7 {
            assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        }
        assert_eq!(cpu.state().gpr[5], 0x3333_4444);
        assert_eq!(cpu.state().gpr[8], 0x1111_2222);
        assert_eq!(cpu.state().gpr[11], 0x5555_6666);
    }

    #[test]
    fn dcbz_coalesces_stores_until_dcbst_dcbi_or_cache_inhibited_store() {
        use crate::ppc::{Ppc32Cpu, StepStatus};
        use rustyppc_core::irq::{CpuId, InterruptController, IrqId};

        struct NoIrq;
        impl rustyppc_core::snapshot::Snapshotable for NoIrq {
            fn snapshot_id(&self) -> &'static str {
                "test.no_irq"
            }
            fn save_state(
                &self,
                _w: &mut dyn rustyppc_core::snapshot::SnapshotWriter,
            ) -> rustyppc_core::snapshot::SnapshotResult<()> {
                Ok(())
            }
            fn load_state(
                &mut self,
                _v: u32,
                _r: &mut dyn rustyppc_core::snapshot::SnapshotReader,
            ) -> rustyppc_core::snapshot::SnapshotResult<()> {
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

        struct RecordingBus {
            mem: Vec<u8>,
            writes: Vec<(u32, u32)>,
        }

        impl RecordingBus {
            fn new(len: usize) -> Self {
                Self {
                    mem: vec![0xAA; len],
                    writes: Vec::new(),
                }
            }
        }

        impl MemoryBus for RecordingBus {
            fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8> {
                self.mem
                    .get(addr.raw() as usize)
                    .copied()
                    .ok_or(BusFault::Unmapped)
            }
            fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16> {
                let off = addr.raw() as usize;
                let s = self.mem.get(off..off + 2).ok_or(BusFault::Unmapped)?;
                Ok(u16::from_be_bytes([s[0], s[1]]))
            }
            fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
                let off = addr.raw() as usize;
                let s = self.mem.get(off..off + 4).ok_or(BusFault::Unmapped)?;
                Ok(u32::from_be_bytes([s[0], s[1], s[2], s[3]]))
            }
            fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64> {
                let hi = u64::from(self.read_u32(addr)?);
                let lo = u64::from(self.read_u32(PhysAddr::new(addr.raw() + 4))?);
                Ok((hi << 32) | lo)
            }
            fn write_u8(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
                let off = addr.raw() as usize;
                let slot = self.mem.get_mut(off).ok_or(BusFault::Unmapped)?;
                *slot = val;
                Ok(())
            }
            fn write_u16(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
                let off = addr.raw() as usize;
                let s = self.mem.get_mut(off..off + 2).ok_or(BusFault::Unmapped)?;
                s.copy_from_slice(&val.to_be_bytes());
                Ok(())
            }
            fn write_u32(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
                let off = addr.raw() as usize;
                let s = self.mem.get_mut(off..off + 4).ok_or(BusFault::Unmapped)?;
                s.copy_from_slice(&val.to_be_bytes());
                self.writes.push((addr.raw() as u32, val));
                Ok(())
            }
            fn write_u64(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
                self.write_u32(addr, (val >> 32) as u32)?;
                self.write_u32(PhysAddr::new(addr.raw() + 4), val as u32)
            }
        }

        let mut bus = RecordingBus::new(0x0006_0000);
        // Program at PA 0x0000_1000 (IR=0, DR=1):
        //   0: dcbz  0, r3        ; allocate copy-back cache line at EA 0x2000_0000 (PA 0x0002_0000)
        //   4: stmw  r24, 0(r3)   ; fill all 8 words in buffered line (zero bus writes yet)
        //   8: lwz   r4, 12(r3)   ; read back buffered word 3 -> r27
        //  12: dcbst 0, r3        ; flush exact 8 words in order to bus
        //  16: dcbz  0, r5        ; allocate line at EA 0x2000_0040 (PA 0x0002_0040)
        //  20: dcbi  0, r5        ; discard line without touching bus memory
        //  24: dcbz  0, r6        ; allocate line at EA 0x2000_0080 (PA 0x0002_0080)
        //  28: stw   r7, 0(r8)    ; cache-inhibited (I=1) store -> flushes dcbz line first
        let prog: [u32; 8] = [
            (31 << 26) | (3 << 11) | (1014 << 1),    // dcbz 0, r3
            (47 << 26) | (24 << 21) | (3 << 16),     // stmw r24, 0(r3)
            (32 << 26) | (4 << 21) | (3 << 16) | 12, // lwz r4, 12(r3)
            (31 << 26) | (3 << 11) | (54 << 1),      // dcbst 0, r3
            (31 << 26) | (5 << 11) | (1014 << 1),    // dcbz 0, r5
            (31 << 26) | (5 << 11) | (470 << 1),     // dcbi 0, r5
            (31 << 26) | (6 << 11) | (1014 << 1),    // dcbz 0, r6
            (36 << 26) | (7 << 21) | (8 << 16),      // stw r7, 0(r8)
        ];
        for (i, &w) in prog.iter().enumerate() {
            bus.write_u32(PhysAddr::from_u32(0x1000 + (i as u32) * 4), w)
                .unwrap();
        }
        bus.writes.clear();

        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        {
            let st = cpu.state_mut();
            st.pc = 0x1000;
            st.msr = msr::DR;
            st.hid0 |= 1 << (31 - 17); // DCE=1
            // DBAT0: EA 0x2000_0000 -> PA 0x0002_0000, 128 KiB, copy-back (WIMG=0010), RW.
            st.dbat[0] = BatPair {
                upper: 0x2000_0000 | 0b10,
                lower: 0x0002_0000 | (0b0010 << 3) | 0b10,
            };
            // DBAT1: EA 0x3000_0000 -> PA 0x0004_0000, 128 KiB, cache-inhibited (WIMG=0101), RW.
            st.dbat[1] = BatPair {
                upper: 0x3000_0000 | 0b10,
                lower: 0x0004_0000 | (0b0101 << 3) | 0b10,
            };
            st.gpr[3] = 0x2000_0000;
            st.gpr[5] = 0x2000_0040;
            st.gpr[6] = 0x2000_0080;
            st.gpr[7] = 0xDEAD_BEEF;
            st.gpr[8] = 0x3000_0000;
            for i in 0..8u32 {
                st.gpr[24 + i as usize] = 0x1000_0000 + i;
            }
        }
        let irq = NoIrq;

        // Steps 0..=2: dcbz + stmw + lwz -> zero premature bus writes, buffered read sees r27.
        for _ in 0..3 {
            assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        }
        assert!(bus.writes.is_empty());
        assert_eq!(cpu.state().gpr[4], 0x1000_0003);

        // Step 3: dcbst flushes exactly 8 words with final data (no zero burst).
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(bus.writes.len(), 8);
        for i in 0..8u32 {
            assert_eq!(
                bus.writes[i as usize],
                (0x0002_0000 + i * 4, 0x1000_0000 + i)
            );
        }

        // Steps 4..=5: dcbz + dcbi leaves bus memory untouched (still 0xAA).
        bus.writes.clear();
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert!(bus.writes.is_empty());
        assert!(bus.mem[0x0002_0040..0x0002_0060].iter().all(|&b| b == 0xAA));

        // Steps 6..=7: dcbz followed by I=1 store flushes the 8 zero words before the MMIO write.
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert!(bus.writes.is_empty());
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(bus.writes.len(), 9);
        for i in 0..8u32 {
            assert_eq!(bus.writes[i as usize], (0x0002_0080 + i * 4, 0));
        }
        assert_eq!(bus.writes[8], (0x0004_0000, 0xDEAD_BEEF));
    }

    #[test]
    fn mtsr_and_mtsrin_invalidate_only_target_segment_and_skip_unchanged() {
        use crate::ppc::{Ppc32Cpu, StepStatus};
        use rustyppc_core::irq::{CpuId, InterruptController, IrqId};
        use rustyppc_core::snapshot::{
            SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
        };

        struct NoIrq;
        impl Snapshotable for NoIrq {
            fn snapshot_id(&self) -> &'static str {
                "test.no_irq"
            }
            fn save_state(&self, _: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
                Ok(())
            }
            fn load_state(&mut self, _: u32, _: &mut dyn SnapshotReader) -> SnapshotResult<()> {
                Ok(())
            }
        }
        impl InterruptController for NoIrq {
            fn is_pending_for(&self, _: CpuId) -> bool {
                false
            }
            fn acknowledge(&mut self, _: CpuId) -> Option<IrqId> {
                None
            }
            fn reset(&mut self, _: bool) {}
        }

        let mut bus = CountingBus::new(0x0006_0000);
        bus.write_u32(PhysAddr::from_u32(0x0002_0000), 0x1111_0001)
            .unwrap();
        bus.write_u32(PhysAddr::from_u32(0x0002_1000), 0x2222_0002)
            .unwrap();
        bus.write_u32(PhysAddr::from_u32(0x0002_2000), 0x3333_0003)
            .unwrap();

        let sdr1 = 0x0001_0000;
        let ea_seg1 = 0x1000_1000;
        let ea_seg2 = 0x2000_2000;
        write_pte(&mut bus, sdr1, 0x10, ea_seg1, 0x0002_0000, 0b0010, 0b10);
        write_pte(&mut bus, sdr1, 0x11, ea_seg1, 0x0002_2000, 0b0010, 0b10);
        write_pte(&mut bus, sdr1, 0x20, ea_seg2, 0x0002_1000, 0b0010, 0b10);

        // Program at PA 0x1000 (IR=0, DR=1):
        //   0: lwz   r4, 0(r1)      ; fill seg1 (VSID 0x10 -> 0x1111_0001)
        //   4: lwz   r5, 0(r2)      ; fill seg2 (VSID 0x20 -> 0x2222_0002)
        //   8: mtsr  1, r6          ; unchanged VSID 0x10 -> must NOT invalidate seg1 or seg2
        //  12: lwz   r8, 0(r1)      ; seg1 hit (0 HTAB walks)
        //  16: mtsr  1, r7          ; change seg1 to VSID 0x11 -> invalidates ONLY seg1
        //  20: lwz   r9, 0(r2)      ; seg2 still warm (0 HTAB walks)
        //  24: lwz   r10, 0(r1)     ; seg1 refills -> 0x3333_0003
        //  28: mtsrin r6, r1        ; switch seg1 back to VSID 0x10 via mtsrin
        //  32: lwz   r11, 0(r2)     ; seg2 still warm (0 HTAB walks)
        //  36: lwz   r12, 0(r1)     ; seg1 refills -> 0x1111_0001
        let prog: [u32; 10] = [
            (32 << 26) | (4 << 21) | (1 << 16),
            (32 << 26) | (5 << 21) | (2 << 16),
            (31 << 26) | (6 << 21) | (1 << 16) | (210 << 1),
            (32 << 26) | (8 << 21) | (1 << 16),
            (31 << 26) | (7 << 21) | (1 << 16) | (210 << 1),
            (32 << 26) | (9 << 21) | (2 << 16),
            (32 << 26) | (10 << 21) | (1 << 16),
            (31 << 26) | (6 << 21) | (1 << 11) | (242 << 1),
            (32 << 26) | (11 << 21) | (2 << 16),
            (32 << 26) | (12 << 21) | (1 << 16),
        ];
        for (i, &w) in prog.iter().enumerate() {
            bus.write_u32(PhysAddr::from_u32(0x1000 + (i as u32) * 4), w)
                .unwrap();
        }

        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        {
            let st = cpu.state_mut();
            st.pc = 0x1000;
            st.msr = msr::DR;
            st.sdr1 = sdr1;
            st.sr[1] = 0x10;
            st.sr[2] = 0x20;
            st.gpr[1] = ea_seg1;
            st.gpr[2] = ea_seg2;
            st.gpr[6] = 0x10;
            st.gpr[7] = 0x11;
        }
        let irq = NoIrq;

        // Steps 0..=1: initial misses populate seg1 and seg2.
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().gpr[4], 0x1111_0001);
        assert_eq!(cpu.state().gpr[5], 0x2222_0002);

        // Steps 2..=3: unchanged mtsr + seg1 reload -> zero HTAB reads (only 2 instruction fetches + 1 data read).
        let reads_before = bus.reads;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(bus.reads - reads_before, 3);
        assert_eq!(cpu.state().gpr[8], 0x1111_0001);

        // Steps 4..=5: mtsr changes seg1, then seg2 load -> seg2 must still hit TLB (0 HTAB reads).
        let reads_before = bus.reads;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(bus.reads - reads_before, 3);
        assert_eq!(cpu.state().gpr[9], 0x2222_0002);

        // Step 6: seg1 load refills via new VSID 0x11 -> 0x3333_0003.
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().gpr[10], 0x3333_0003);

        // Steps 7..=8: mtsrin changes seg1 back, then seg2 load -> seg2 still warm (0 HTAB reads).
        let reads_before = bus.reads;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(bus.reads - reads_before, 3);
        assert_eq!(cpu.state().gpr[11], 0x2222_0002);

        // Step 9: seg1 load refills via VSID 0x10 -> 0x1111_0001.
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().gpr[12], 0x1111_0001);
    }
}
