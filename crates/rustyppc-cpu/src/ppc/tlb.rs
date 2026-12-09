//! Direct-mapped software TLB for 32-bit `PowerPC` address translation (`MPCFPE32B §7`).
//!
//! Caches successful 4 KiB translations returned by [`crate::ppc::mmu::translate`] in separate
//! instruction-fetch, data-load, and data-store tables so `R`/`C` page-table updates and
//! read/write permissions remain architecturally exact. Entries encode `MSR[PR]` in the tag so
//! kernel/user privilege transitions never require a flush. This cache is non-architectural and
//! is cleared on hard reset, mutable state access, and snapshot load.

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::MemoryBus;

use crate::ppc::exception::msr;
use crate::ppc::mmu::{self, AccessKind, TranslateError, Translation, Wimg};
use crate::ppc::profile::Ppc32Profile;
use crate::ppc::state::Ppc32State;

const TLB_ENTRIES: usize = 512;
const TLB_INDEX_MASK: usize = TLB_ENTRIES - 1;
const PAGE_OFFSET_MASK: u32 = 0x0FFF;
const PAGE_BASE_MASK: u32 = !PAGE_OFFSET_MASK;
const TAG_VALID: u32 = 1;
const TAG_USER: u32 = 1 << 1;
const DABR_ENABLE_MASK: u32 = 0b11;

#[derive(Clone, Copy, Default)]
struct TlbEntry {
    /// `(ea & !0xFFF) | TAG_VALID | (PR ? TAG_USER : 0)`; `0` denotes an invalid slot.
    tag: u32,
    /// `(pa & !0xFFF) | (wimg.0 as u32)`.
    pa_and_wimg: u32,
}

/// Software translation cache split by access kind (`Fetch`, `Load`, `Store`).
#[derive(Clone)]
pub struct SoftTlb {
    itlb: [TlbEntry; TLB_ENTRIES],
    dtlb_r: [TlbEntry; TLB_ENTRIES],
    dtlb_w: [TlbEntry; TLB_ENTRIES],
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
        }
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

    /// Clears all instruction and data translation entries.
    ///
    /// Must be called after mutating segment registers (`mtsr`/`mtsrin`), `SDR1`, or any
    /// `IBAT`/`DBAT` register, as well as on reset and snapshot load.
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
}
