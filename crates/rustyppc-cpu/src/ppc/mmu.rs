//! 32-bit `PowerPC` Memory Management Unit (`MPCFPE32B §7`, `MPC750UM §5`).
//!
//! Implements real addressing mode, standard split IBAT/DBAT translation, segment
//! register decoding, and 32-bit hashed page table (HTAB) walks with `R`/`C` bit
//! updates. Software TLB caching is intentionally omitted at this layer so this
//! translator serves as the architectural reference.

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::{BusFault, MemoryBus};

use crate::ppc::exception::{Exception, isi_srr1, msr};
use crate::ppc::profile::{MmuModel, Ppc32Profile};
use crate::ppc::state::{BatPair, Ppc32State};

const fn ppc_bit(msb0: u32) -> u32 {
    1 << (31 - msb0)
}

/// `DSISR` cause bits for DSI exceptions (`MPCFPE32B Table 6-11`).
pub mod dsisr {
    use super::ppc_bit;

    pub const DIRECT_STORE_ERR: u32 = ppc_bit(0);
    pub const NOT_FOUND: u32 = ppc_bit(1);
    pub const PROTECTION: u32 = ppc_bit(4);
    /// Direct-store segment access (`SR[T] == 1`) or unsupported `lwarx`/`stwcx.` mode.
    pub const DIRECT_STORE: u32 = ppc_bit(5);
    /// Set for store operations, cleared for loads.
    pub const STORE: u32 = ppc_bit(6);
    pub const DABR_MATCH: u32 = ppc_bit(9);
    pub const EAR_DISABLED: u32 = ppc_bit(11);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AccessKind {
    Fetch,
    Load,
    Store,
}

/// Storage control attributes (`WIMG`: bit 3 = `W`, bit 2 = `I`, bit 1 = `M`, bit 0 = `G`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Wimg(pub u8);

impl Wimg {
    /// Default attributes in real addressing mode: `W=0, I=0, M=1, G=1` (`MPC750UM §5.2`).
    pub const REAL_MODE: Self = Self(0b0011);

    pub const fn write_through(self) -> bool {
        (self.0 & 0b1000) != 0
    }

    pub const fn cache_inhibited(self) -> bool {
        (self.0 & 0b0100) != 0
    }

    pub const fn coherent(self) -> bool {
        (self.0 & 0b0010) != 0
    }

    pub const fn guarded(self) -> bool {
        (self.0 & 0b0001) != 0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Translation {
    pub phys: PhysAddr,
    pub wimg: Wimg,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TranslateError {
    /// Architectural ISI or DSI ready for [`crate::ppc::exception::deliver`].
    Exception(Exception),
    /// Page-table walk itself hit a physical bus fault (`TEA#`).
    Bus(BusFault),
}

const DABR_BT: u32 = 1 << 2;
const DABR_DW: u32 = 1 << 1;
const DABR_DR: u32 = 1 << 0;

/// Translates effective address `ea` for `kind`, enforcing `DABR` breakpoints and updating
/// page-table `R`/`C` bits on hit.
pub fn translate<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    kind: AccessKind,
    bus: &mut B,
) -> Result<Translation, TranslateError> {
    translate_inner(state, profile, ea, kind, bus, true, true)
}

/// Translates `ea` with `R`/`C` updates while bypassing `DABR` matching, for cache management
/// instructions other than `dcbz` (`MPCFPE32B §2.3.14`).
pub(crate) fn translate_no_dabr<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    kind: AccessKind,
    bus: &mut B,
) -> Result<Translation, TranslateError> {
    translate_inner(state, profile, ea, kind, bus, true, false)
}

/// Side-effect-free translation for debuggers: never modifies page-table `R`/`C` bits or fires `DABR`.
pub fn translate_readonly<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    kind: AccessKind,
    bus: &mut B,
) -> Result<Translation, TranslateError> {
    translate_inner(state, profile, ea, kind, bus, false, false)
}

fn translate_inner<B: MemoryBus>(
    state: &Ppc32State,
    profile: &Ppc32Profile,
    ea: u32,
    kind: AccessKind,
    bus: &mut B,
    update_rc: bool,
    check_dabr: bool,
) -> Result<Translation, TranslateError> {
    let translation_enabled = match kind {
        AccessKind::Fetch => (state.msr & msr::IR) != 0,
        AccessKind::Load | AccessKind::Store => (state.msr & msr::DR) != 0,
    };
    if !translation_enabled {
        if check_dabr && dabr_matches(state, ea, kind) {
            return Err(TranslateError::Exception(dabr_fault(ea, kind)));
        }
        return Ok(Translation {
            phys: PhysAddr::from_u32(ea),
            wimg: Wimg::REAL_MODE,
        });
    }

    match profile.mmu_model {
        MmuModel::Standard { bat_pairs } => {
            let pairs = usize::from(bat_pairs).min(state.ibat.len());
            let bats = match kind {
                AccessKind::Fetch => &state.ibat[..pairs],
                AccessKind::Load | AccessKind::Store => &state.dbat[..pairs],
            };
            if let Some(res) = lookup_standard_bat(bats, state.msr, ea, kind) {
                let tr = res?;
                if check_dabr && dabr_matches(state, ea, kind) {
                    return Err(TranslateError::Exception(dabr_fault(ea, kind)));
                }
                return Ok(tr);
            }
            walk_htab(state, ea, kind, bus, update_rc, check_dabr)
        }
        MmuModel::Mpc603 => todo!("MPC603 software TLB miss MMU is not yet implemented"),
        MmuModel::Mpc601 => todo!("MPC601 unified BAT and direct-store MMU is not yet implemented"),
    }
}

fn lookup_standard_bat(
    bats: &[BatPair],
    msr_val: u32,
    ea: u32,
    kind: AccessKind,
) -> Option<Result<Translation, TranslateError>> {
    let is_user = (msr_val & msr::PR) != 0;
    let valid_bit = if is_user { 0x0000_0001 } else { 0x0000_0002 };

    for bat in bats {
        if (bat.upper & valid_bit) == 0 {
            continue;
        }
        let bl = (bat.upper & 0x0000_1FFC) >> 2;
        let compare_mask = 0xFFFE_0000 & !(bl << 17);
        if (ea & compare_mask) != (bat.upper & compare_mask) {
            continue;
        }

        let pp = bat.lower & 0x3;
        let permitted = match kind {
            AccessKind::Fetch | AccessKind::Load => pp != 0b00,
            AccessKind::Store => pp == 0b10,
        };
        if !permitted {
            return Some(Err(TranslateError::Exception(protection_fault(ea, kind))));
        }

        let brpn = bat.lower & 0xFFFE_0000;
        let pa = (brpn & compare_mask) | (ea & !compare_mask);
        let raw_wimg = ((bat.lower >> 3) & 0xF) as u8;
        // IBAT registers do not implement the Guarded (G) bit (MPCFPE32B §7.4.1).
        let wimg = match kind {
            AccessKind::Fetch => Wimg(raw_wimg & 0b1110),
            AccessKind::Load | AccessKind::Store => Wimg(raw_wimg),
        };
        return Some(Ok(Translation {
            phys: PhysAddr::from_u32(pa),
            wimg,
        }));
    }
    None
}

fn walk_htab<B: MemoryBus>(
    state: &Ppc32State,
    ea: u32,
    kind: AccessKind,
    bus: &mut B,
    update_rc: bool,
    check_dabr: bool,
) -> Result<Translation, TranslateError> {
    let sr = state.sr[(ea >> 28) as usize];

    // Direct-store segments (SR[T] == 1) are unsupported on standard 32-bit cores (MPC750UM §4.5.3).
    if (sr & 0x8000_0000) != 0 {
        let exc = match kind {
            AccessKind::Fetch => Exception::Isi {
                srr1_flags: isi_srr1::NO_EXEC_OR_GUARDED,
            },
            AccessKind::Load => Exception::Dsi {
                dar: ea,
                dsisr: dsisr::DIRECT_STORE,
            },
            AccessKind::Store => Exception::Dsi {
                dar: ea,
                dsisr: dsisr::DIRECT_STORE | dsisr::STORE,
            },
        };
        return Err(TranslateError::Exception(exc));
    }

    // No-execute segment check precedes page-table lookup (MPCFPE32B §7.5.2).
    if kind == AccessKind::Fetch && (sr & 0x1000_0000) != 0 {
        return Err(TranslateError::Exception(Exception::Isi {
            srr1_flags: isi_srr1::NO_EXEC_OR_GUARDED,
        }));
    }

    let vsid = sr & 0x00FF_FFFF;
    let page_index = (ea >> 12) & 0xFFFF;
    let api = (ea >> 22) & 0x3F;
    let h1 = (vsid & 0x7_FFFF) ^ page_index;
    let h2 = (!h1) & 0x7_FFFF;

    let (pte1_pa, pte1) = match search_pteg(state.sdr1, vsid, api, h1, false, bus)? {
        Some(hit) => hit,
        None => match search_pteg(state.sdr1, vsid, api, h2, true, bus)? {
            Some(hit) => hit,
            None => return Err(TranslateError::Exception(not_found_fault(ea, kind))),
        },
    };

    let wimg = Wimg(((pte1 >> 3) & 0xF) as u8);
    if kind == AccessKind::Fetch && wimg.guarded() {
        return Err(TranslateError::Exception(Exception::Isi {
            srr1_flags: isi_srr1::NO_EXEC_OR_GUARDED,
        }));
    }

    let key = if (state.msr & msr::PR) == 0 {
        (sr & 0x4000_0000) != 0 // Ks
    } else {
        (sr & 0x2000_0000) != 0 // Ku
    };
    let pp = pte1 & 0x3;
    if !page_permitted(key, pp, kind) {
        return Err(TranslateError::Exception(protection_fault(ea, kind)));
    }
    if check_dabr && dabr_matches(state, ea, kind) {
        return Err(TranslateError::Exception(dabr_fault(ea, kind)));
    }

    if update_rc {
        const PTE_R: u32 = 1 << (31 - 23);
        const PTE_C: u32 = 1 << (31 - 24);
        let mut updated = pte1 | PTE_R;
        if kind == AccessKind::Store {
            updated |= PTE_C;
        }
        if updated != pte1 {
            bus.write_u32(pte1_pa, updated)
                .map_err(TranslateError::Bus)?;
        }
    }

    let pa = (pte1 & 0xFFFF_F000) | (ea & 0x0FFF);
    Ok(Translation {
        phys: PhysAddr::from_u32(pa),
        wimg,
    })
}

fn search_pteg<B: MemoryBus>(
    sdr1: u32,
    vsid: u32,
    api: u32,
    hash: u32,
    secondary: bool,
    bus: &mut B,
) -> Result<Option<(PhysAddr, u32)>, TranslateError> {
    let htaborg = sdr1 & 0xFFFF_0000;
    let htabmask = sdr1 & 0x01FF;
    let pteg_pa = htaborg | (((hash >> 10) & htabmask) << 16) | ((hash & 0x3FF) << 6);
    let expected_pte0 = 0x8000_0000 | (vsid << 7) | (u32::from(secondary) << 6) | api;

    for slot in 0..8u32 {
        let entry_pa = pteg_pa + slot * 8;
        let pte0 = bus
            .read_u32(PhysAddr::from_u32(entry_pa))
            .map_err(TranslateError::Bus)?;
        if pte0 == expected_pte0 {
            let pte1_pa = PhysAddr::from_u32(entry_pa + 4);
            let pte1 = bus.read_u32(pte1_pa).map_err(TranslateError::Bus)?;
            return Ok(Some((pte1_pa, pte1)));
        }
    }
    Ok(None)
}

/// Evaluates 32-bit page protection (`MPCFPE32B Table 7-11`).
const fn page_permitted(key: bool, pp: u32, kind: AccessKind) -> bool {
    match (key, pp) {
        (false, 0b00..=0b10) => true,
        (false, 0b11) => !matches!(kind, AccessKind::Store),
        (true, 0b00) => false,
        (true, 0b01 | 0b11) => !matches!(kind, AccessKind::Store),
        (true, 0b10) => true,
        _ => false,
    }
}

const fn not_found_fault(ea: u32, kind: AccessKind) -> Exception {
    match kind {
        AccessKind::Fetch => Exception::Isi {
            srr1_flags: isi_srr1::NOT_FOUND,
        },
        AccessKind::Load => Exception::Dsi {
            dar: ea,
            dsisr: dsisr::NOT_FOUND,
        },
        AccessKind::Store => Exception::Dsi {
            dar: ea,
            dsisr: dsisr::NOT_FOUND | dsisr::STORE,
        },
    }
}

const fn dabr_matches(state: &Ppc32State, ea: u32, kind: AccessKind) -> bool {
    let access_enabled = match kind {
        AccessKind::Fetch => return false,
        AccessKind::Load => (state.dabr & DABR_DR) != 0,
        AccessKind::Store => (state.dabr & DABR_DW) != 0,
    };
    if !access_enabled {
        return false;
    }
    let bt_matches = ((state.dabr & DABR_BT) != 0) == ((state.msr & msr::DR) != 0);
    bt_matches && (ea & !7) == (state.dabr & !7)
}

const fn dabr_fault(ea: u32, kind: AccessKind) -> Exception {
    let store_bit = if matches!(kind, AccessKind::Store) {
        dsisr::STORE
    } else {
        0
    };
    Exception::Dsi {
        dar: ea,
        dsisr: dsisr::DABR_MATCH | store_bit,
    }
}

const fn protection_fault(ea: u32, kind: AccessKind) -> Exception {
    match kind {
        AccessKind::Fetch => Exception::Isi {
            srr1_flags: isi_srr1::PROTECTION,
        },
        AccessKind::Load => Exception::Dsi {
            dar: ea,
            dsisr: dsisr::PROTECTION,
        },
        AccessKind::Store => Exception::Dsi {
            dar: ea,
            dsisr: dsisr::PROTECTION | dsisr::STORE,
        },
    }
}

#[cfg(test)]
mod tests {
    use rustyppc_core::bus::BusResult;

    use super::*;
    use crate::ppc::mpc750;

    struct FlatBus {
        mem: Vec<u8>,
        fail_with_tea: bool,
    }

    impl FlatBus {
        fn new(size: usize) -> Self {
            Self {
                mem: vec![0; size],
                fail_with_tea: false,
            }
        }
    }

    impl MemoryBus for FlatBus {
        fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8> {
            if self.fail_with_tea {
                return Err(BusFault::TransferError);
            }
            self.mem
                .get(addr.raw() as usize)
                .copied()
                .ok_or(BusFault::Unmapped)
        }

        fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16> {
            let b0 = self.read_u8(addr)?;
            let b1 = self.read_u8(PhysAddr::new(addr.raw() + 1))?;
            Ok(u16::from_be_bytes([b0, b1]))
        }

        fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
            if self.fail_with_tea {
                return Err(BusFault::TransferError);
            }
            let base = addr.raw() as usize;
            let bytes: [u8; 4] = self
                .mem
                .get(base..base + 4)
                .ok_or(BusFault::Unmapped)?
                .try_into()
                .unwrap();
            Ok(u32::from_be_bytes(bytes))
        }

        fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64> {
            let hi = u64::from(self.read_u32(addr)?);
            let lo = u64::from(self.read_u32(PhysAddr::new(addr.raw() + 4))?);
            Ok((hi << 32) | lo)
        }

        fn write_u8(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
            if self.fail_with_tea {
                return Err(BusFault::TransferError);
            }
            let slot = self
                .mem
                .get_mut(addr.raw() as usize)
                .ok_or(BusFault::Unmapped)?;
            *slot = val;
            Ok(())
        }

        fn write_u16(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
            let b = val.to_be_bytes();
            self.write_u8(addr, b[0])?;
            self.write_u8(PhysAddr::new(addr.raw() + 1), b[1])
        }

        fn write_u32(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
            if self.fail_with_tea {
                return Err(BusFault::TransferError);
            }
            let base = addr.raw() as usize;
            let slice = self.mem.get_mut(base..base + 4).ok_or(BusFault::Unmapped)?;
            slice.copy_from_slice(&val.to_be_bytes());
            Ok(())
        }

        fn write_u64(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
            self.write_u32(addr, (val >> 32) as u32)?;
            self.write_u32(PhysAddr::new(addr.raw() + 4), val as u32)
        }
    }

    struct PteSpec {
        vsid: u32,
        ea: u32,
        secondary: bool,
        slot: u32,
        rpn_pa: u32,
        wimg: u8,
        pp: u32,
    }

    fn write_pte(bus: &mut FlatBus, sdr1: u32, spec: PteSpec) -> PhysAddr {
        let page_index = (spec.ea >> 12) & 0xFFFF;
        let api = (spec.ea >> 22) & 0x3F;
        let h1 = (spec.vsid & 0x7_FFFF) ^ page_index;
        let hash = if spec.secondary { (!h1) & 0x7_FFFF } else { h1 };
        let htaborg = sdr1 & 0xFFFF_0000;
        let htabmask = sdr1 & 0x01FF;
        let pteg_pa = htaborg | (((hash >> 10) & htabmask) << 16) | ((hash & 0x3FF) << 6);
        let pte0 = 0x8000_0000 | (spec.vsid << 7) | (u32::from(spec.secondary) << 6) | api;
        let pte1 =
            (spec.rpn_pa & 0xFFFF_F000) | (u32::from(spec.wimg & 0xF) << 3) | (spec.pp & 0x3);
        let entry_pa = pteg_pa + spec.slot * 8;
        bus.write_u32(PhysAddr::from_u32(entry_pa), pte0).unwrap();
        let pte1_pa = PhysAddr::from_u32(entry_pa + 4);
        bus.write_u32(pte1_pa, pte1).unwrap();
        pte1_pa
    }

    #[test]
    fn real_mode_passes_through_with_default_wimg() {
        let state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = FlatBus::new(0);

        let fetch = translate(
            &state,
            &mpc750::PROFILE,
            0xFFF0_0100,
            AccessKind::Fetch,
            &mut bus,
        );
        assert_eq!(
            fetch,
            Ok(Translation {
                phys: PhysAddr::from_u32(0xFFF0_0100),
                wimg: Wimg::REAL_MODE,
            })
        );
        assert!(Wimg::REAL_MODE.coherent());
        assert!(Wimg::REAL_MODE.guarded());
        assert!(!Wimg::REAL_MODE.cache_inhibited());
    }

    #[test]
    fn standard_bat_sizes_privileges_and_permissions() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        state.msr = msr::IR | msr::DR;
        let mut bus = FlatBus::new(0);

        // DBAT0: 256 MiB (BL = 0x7FF), EA 0xF000_0000 -> PA 0x8000_0000, Vs=1 Vp=0, I+G, RW (PP=10)
        state.dbat[0] = BatPair {
            upper: 0xF000_0000 | (0x7FF << 2) | 0b10,
            lower: 0x8000_0000 | (0b0101 << 3) | 0b10,
        };
        let hit = translate(
            &state,
            &mpc750::PROFILE,
            0xF345_6789,
            AccessKind::Store,
            &mut bus,
        );
        assert_eq!(
            hit,
            Ok(Translation {
                phys: PhysAddr::from_u32(0x8345_6789),
                wimg: Wimg(0b0101),
            })
        );

        // DBAT1: 128 KiB (BL = 0x000), read-only (PP=01), user-valid (Vp=1)
        state.dbat[1] = BatPair {
            upper: 0x1000_0000 | 0b01,
            lower: 0x0020_0000 | (0b0010 << 3) | 0b01,
        };
        state.msr |= msr::PR;
        let load = translate(
            &state,
            &mpc750::PROFILE,
            0x1001_ABCD,
            AccessKind::Load,
            &mut bus,
        );
        assert_eq!(
            load,
            Ok(Translation {
                phys: PhysAddr::from_u32(0x0021_ABCD),
                wimg: Wimg(0b0010),
            })
        );
        let store_err = translate(
            &state,
            &mpc750::PROFILE,
            0x1001_ABCD,
            AccessKind::Store,
            &mut bus,
        );
        assert_eq!(
            store_err,
            Err(TranslateError::Exception(Exception::Dsi {
                dar: 0x1001_ABCD,
                dsisr: dsisr::PROTECTION | dsisr::STORE,
            }))
        );

        // IBAT0: 1 MiB (BL = 0x007), G bit set in lower is ignored on instruction fetch.
        state.ibat[0] = BatPair {
            upper: 0x2000_0000 | (0x007 << 2) | 0b01,
            lower: 0x0040_0000 | (0b0011 << 3) | 0b01,
        };
        let fetch = translate(
            &state,
            &mpc750::PROFILE,
            0x200F_0004,
            AccessKind::Fetch,
            &mut bus,
        );
        assert_eq!(
            fetch,
            Ok(Translation {
                phys: PhysAddr::from_u32(0x004F_0004),
                wimg: Wimg(0b0010),
            })
        );
    }

    #[test]
    fn htab_primary_secondary_and_rc_updates() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        state.msr = msr::IR | msr::DR;
        // 64 KiB page table at PA 0x0001_0000 (HTABMASK = 0)
        state.sdr1 = 0x0001_0000;
        let vsid = 0x0012_3456;
        state.sr[3] = vsid; // EA 0x3xxx_xxxx -> SR[3], Ks=0, Ku=0, N=0, T=0

        let mut bus = FlatBus::new(0x0003_0000);
        let ea1 = 0x3045_6789;
        let pte1_pa = write_pte(
            &mut bus,
            state.sdr1,
            PteSpec {
                vsid,
                ea: ea1,
                secondary: false,
                slot: 3,
                rpn_pa: 0x0080_1000,
                wimg: 0b0010,
                pp: 0b10,
            },
        );

        // Readonly translation must not touch R or C bits.
        let peek = translate_readonly(&state, &mpc750::PROFILE, ea1, AccessKind::Store, &mut bus);
        assert_eq!(
            peek,
            Ok(Translation {
                phys: PhysAddr::from_u32(0x0080_1789),
                wimg: Wimg(0b0010),
            })
        );
        assert_eq!(bus.read_u32(pte1_pa).unwrap() & 0x0180, 0);

        // Normal load sets R (bit 23 = 0x0100) only.
        translate(&state, &mpc750::PROFILE, ea1, AccessKind::Load, &mut bus).unwrap();
        assert_eq!(bus.read_u32(pte1_pa).unwrap() & 0x0180, 0x0100);

        // Normal store sets both R and C (0x0180).
        translate(&state, &mpc750::PROFILE, ea1, AccessKind::Store, &mut bus).unwrap();
        assert_eq!(bus.read_u32(pte1_pa).unwrap() & 0x0180, 0x0180);

        // Secondary PTEG hit (H = 1).
        let ea2 = 0x3ABC_D010;
        write_pte(
            &mut bus,
            state.sdr1,
            PteSpec {
                vsid,
                ea: ea2,
                secondary: true,
                slot: 7,
                rpn_pa: 0x0090_2000,
                wimg: 0b0010,
                pp: 0b10,
            },
        );
        let hit2 = translate(&state, &mpc750::PROFILE, ea2, AccessKind::Fetch, &mut bus);
        assert_eq!(
            hit2,
            Ok(Translation {
                phys: PhysAddr::from_u32(0x0090_2010),
                wimg: Wimg(0b0010),
            })
        );

        // Missing page raises DSI NOT_FOUND | STORE on write.
        let miss = translate(
            &state,
            &mpc750::PROFILE,
            0x3000_0000,
            AccessKind::Store,
            &mut bus,
        );
        assert_eq!(
            miss,
            Err(TranslateError::Exception(Exception::Dsi {
                dar: 0x3000_0000,
                dsisr: dsisr::NOT_FOUND | dsisr::STORE,
            }))
        );
    }

    #[test]
    fn segment_flags_guarded_fetch_and_protection_do_not_set_rc() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        state.msr = msr::IR | msr::DR | msr::PR; // user mode
        state.sdr1 = 0x0001_0000;
        let mut bus = FlatBus::new(0x0003_0000);

        // Direct-store segment (T=1)
        state.sr[1] = 0x8000_0001;
        assert_eq!(
            translate(
                &state,
                &mpc750::PROFILE,
                0x1000_0000,
                AccessKind::Load,
                &mut bus
            ),
            Err(TranslateError::Exception(Exception::Dsi {
                dar: 0x1000_0000,
                dsisr: dsisr::DIRECT_STORE,
            }))
        );

        // No-execute segment (N=1) rejects fetch before walking HTAB
        state.sr[2] = 0x1000_0002;
        assert_eq!(
            translate(
                &state,
                &mpc750::PROFILE,
                0x2000_0000,
                AccessKind::Fetch,
                &mut bus
            ),
            Err(TranslateError::Exception(Exception::Isi {
                srr1_flags: isi_srr1::NO_EXEC_OR_GUARDED,
            }))
        );

        // User mode with Ku=1 (bit 2 = 0x2000_0000), PP=01 (RO) and G=1
        let vsid = 0x0000_0042;
        state.sr[4] = 0x2000_0000 | vsid;
        let ea = 0x4000_1000;
        let pte1_pa = write_pte(
            &mut bus,
            state.sdr1,
            PteSpec {
                vsid,
                ea,
                secondary: false,
                slot: 0,
                rpn_pa: 0x0050_0000,
                wimg: 0b0011,
                pp: 0b01,
            },
        );

        // Guarded instruction fetch fails with ISI NO_EXEC_OR_GUARDED without setting R.
        assert_eq!(
            translate(&state, &mpc750::PROFILE, ea, AccessKind::Fetch, &mut bus),
            Err(TranslateError::Exception(Exception::Isi {
                srr1_flags: isi_srr1::NO_EXEC_OR_GUARDED,
            }))
        );
        assert_eq!(bus.read_u32(pte1_pa).unwrap() & 0x0180, 0);

        // Store to read-only page fails with DSI PROTECTION | STORE without setting R/C.
        assert_eq!(
            translate(&state, &mpc750::PROFILE, ea, AccessKind::Store, &mut bus),
            Err(TranslateError::Exception(Exception::Dsi {
                dar: ea,
                dsisr: dsisr::PROTECTION | dsisr::STORE,
            }))
        );
        assert_eq!(bus.read_u32(pte1_pa).unwrap() & 0x0180, 0);

        // Bus TEA during page-table walk propagates as TranslateError::Bus.
        bus.fail_with_tea = true;
        assert_eq!(
            translate(&state, &mpc750::PROFILE, ea, AccessKind::Load, &mut bus),
            Err(TranslateError::Bus(BusFault::TransferError))
        );
    }

    #[test]
    fn dabr_matches_real_bat_htab_priorities_and_skips_readonly_and_cache() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = FlatBus::new(0x0003_0000);

        // 1. Real mode (MSR[DR]=0): DABR[BT=0, DR=1] matches doubleword 0x0000_1230..=0x0000_1237 on load.
        state.msr = 0;
        state.dabr = 0x0000_1230 | DABR_DR;
        assert_eq!(
            translate(
                &state,
                &mpc750::PROFILE,
                0x0000_1234,
                AccessKind::Load,
                &mut bus
            ),
            Err(TranslateError::Exception(Exception::Dsi {
                dar: 0x0000_1234,
                dsisr: dsisr::DABR_MATCH,
            }))
        );
        // Store does not match when DW=0; fetch never matches DABR; readonly and cache helpers ignore DABR.
        assert!(
            translate(
                &state,
                &mpc750::PROFILE,
                0x0000_1234,
                AccessKind::Store,
                &mut bus
            )
            .is_ok()
        );
        assert!(
            translate(
                &state,
                &mpc750::PROFILE,
                0x0000_1234,
                AccessKind::Fetch,
                &mut bus
            )
            .is_ok()
        );
        assert!(
            translate_readonly(
                &state,
                &mpc750::PROFILE,
                0x0000_1234,
                AccessKind::Load,
                &mut bus
            )
            .is_ok()
        );
        assert!(
            translate_no_dabr(
                &state,
                &mpc750::PROFILE,
                0x0000_1234,
                AccessKind::Load,
                &mut bus
            )
            .is_ok()
        );

        // 2. Virtual mode (MSR[DR]=1) with BAT: protection fault (priority 7) beats DABR (priority 10).
        state.msr = msr::DR;
        state.dbat[0] = BatPair {
            upper: 0x1000_0000 | 0b10, // 128 KiB, Vs=1
            lower: 0x0010_0000 | 0b01, // read-only (PP=01)
        };
        state.dabr = 0x1000_0040 | DABR_BT | DABR_DW | DABR_DR;
        assert_eq!(
            translate(
                &state,
                &mpc750::PROFILE,
                0x1000_0044,
                AccessKind::Store,
                &mut bus
            ),
            Err(TranslateError::Exception(Exception::Dsi {
                dar: 0x1000_0044,
                dsisr: dsisr::PROTECTION | dsisr::STORE,
            }))
        );
        // Load is permitted by BAT -> DABR fires.
        assert_eq!(
            translate(
                &state,
                &mpc750::PROFILE,
                0x1000_0044,
                AccessKind::Load,
                &mut bus
            ),
            Err(TranslateError::Exception(Exception::Dsi {
                dar: 0x1000_0044,
                dsisr: dsisr::DABR_MATCH,
            }))
        );

        // 3. HTAB hit with DABR match on store sets DABR_MATCH | STORE and does not mark C=1.
        state.sdr1 = 0x0001_0000;
        let vsid = 0x0000_0099;
        state.sr[5] = vsid;
        let ea = 0x5000_2008;
        let pte1_pa = write_pte(
            &mut bus,
            state.sdr1,
            PteSpec {
                vsid,
                ea,
                secondary: false,
                slot: 0,
                rpn_pa: 0x0020_0000,
                wimg: 0b0010,
                pp: 0b10,
            },
        );
        state.dabr = (ea & !7) | DABR_BT | DABR_DW;
        assert_eq!(
            translate(
                &state,
                &mpc750::PROFILE,
                ea + 4,
                AccessKind::Store,
                &mut bus
            ),
            Err(TranslateError::Exception(Exception::Dsi {
                dar: ea + 4,
                dsisr: dsisr::DABR_MATCH | dsisr::STORE,
            }))
        );
        assert_eq!(bus.read_u32(pte1_pa).unwrap() & 0x0180, 0);

        // Mismatched BT bit suppresses DABR match and allows translation + R/C update.
        state.dabr = (ea & !7) | DABR_DW; // BT=0 while MSR[DR]=1
        assert!(
            translate(
                &state,
                &mpc750::PROFILE,
                ea + 4,
                AccessKind::Store,
                &mut bus
            )
            .is_ok()
        );
        assert_eq!(bus.read_u32(pte1_pa).unwrap() & 0x0180, 0x0180);
    }
}
