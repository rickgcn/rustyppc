//! 32-bit `PowerPC` and `MPC750` Special-Purpose Register (`SPR`) access (`MPC750UM §2.1`, `Table 2-48`, `Table 2-49`).

use crate::ppc::exception::{Exception, msr, program_srr1};
use crate::ppc::profile::{MmuModel, Ppc32Profile};
use crate::ppc::state::Ppc32State;

const XER_MASK: u32 = 0xE000_007F;
const HID0_ICFI: u32 = 1 << (31 - 20);
const HID0_DCFI: u32 = 1 << (31 - 21);
/// Writable `L2CR` bits `0..=18` (MSB-0); bits `19..=30` are reserved and bit `31` (`L2IP`) is RO (`MPC750UM Table 2-18`).
const L2CR_WRITABLE_MASK: u32 = 0xFFFF_E000;

/// Logical 10-bit SPR and TBR numbers (`MPC750UM Table 2-48`, `Table 2-49`).
pub mod id {
    pub const XER: u16 = 1;
    pub const LR: u16 = 8;
    pub const CTR: u16 = 9;
    pub const DSISR: u16 = 18;
    pub const DAR: u16 = 19;
    pub const DEC: u16 = 22;
    pub const SDR1: u16 = 25;
    pub const SRR0: u16 = 26;
    pub const SRR1: u16 = 27;
    pub const TBL_RO: u16 = 268;
    pub const TBU_RO: u16 = 269;
    pub const SPRG0: u16 = 272;
    pub const SPRG7: u16 = 279;
    pub const EAR: u16 = 282;
    pub const TBL_WO: u16 = 284;
    pub const TBU_WO: u16 = 285;
    pub const PVR: u16 = 287;
    pub const IBAT0U: u16 = 528;
    pub const IBAT3L: u16 = 535;
    pub const DBAT0U: u16 = 536;
    pub const DBAT3L: u16 = 543;
    pub const IBAT4U: u16 = 560;
    pub const IBAT7L: u16 = 567;
    pub const DBAT4U: u16 = 568;
    pub const DBAT7L: u16 = 575;
    pub const UMMCR0: u16 = 936;
    pub const UPMC1: u16 = 937;
    pub const UPMC2: u16 = 938;
    pub const USIA: u16 = 939;
    pub const UMMCR1: u16 = 940;
    pub const UPMC3: u16 = 941;
    pub const UPMC4: u16 = 942;
    pub const USDA: u16 = 943;
    pub const MMCR0: u16 = 952;
    pub const PMC1: u16 = 953;
    pub const PMC2: u16 = 954;
    pub const SIA: u16 = 955;
    pub const MMCR1: u16 = 956;
    pub const PMC3: u16 = 957;
    pub const PMC4: u16 = 958;
    pub const SDA: u16 = 959;
    pub const HID0: u16 = 1008;
    pub const HID1: u16 = 1009;
    pub const IABR: u16 = 1010;
    pub const DABR: u16 = 1013;
    pub const L2CR: u16 = 1017;
    pub const L3CR: u16 = 1018;
    pub const ICTC: u16 = 1019;
    pub const THRM1: u16 = 1020;
    pub const THRM2: u16 = 1021;
    pub const THRM3: u16 = 1022;
}

/// Decodes the split 10-bit SPR/TBR field extracted from instruction bits `11..=20` (MSB-0)
/// into a logical register number (`MPC750UM Table 2-48 Note 1`).
pub const fn decode_spr_field(encoded: u32) -> u16 {
    let lo = (encoded >> 5) & 0x1F;
    let hi = encoded & 0x1F;
    ((hi << 5) | lo) as u16
}

/// Reads Time Base register `tbr` for the `mftb` instruction (`268` = `TBL`, `269` = `TBU`).
pub fn read_tbr(state: &Ppc32State, tbr: u16) -> Result<u32, Exception> {
    match tbr {
        id::TBL_RO => Ok(state.tb as u32),
        id::TBU_RO => Ok((state.tb >> 32) as u32),
        _ => Err(illegal_program()),
    }
}

/// Reads logical SPR `spr` for `mfspr`, enforcing privilege checks and profile feature gates.
pub fn read(state: &Ppc32State, profile: &Ppc32Profile, spr: u16) -> Result<u32, Exception> {
    check_supervisor(state, spr)?;

    match spr {
        id::XER => Ok(state.xer),
        id::LR => Ok(state.lr),
        id::CTR => Ok(state.ctr),
        id::DSISR => Ok(state.dsisr),
        id::DAR => Ok(state.dar),
        id::DEC => Ok(state.dec),
        id::SDR1 => Ok(state.sdr1),
        id::SRR0 => Ok(state.srr0),
        id::SRR1 => Ok(state.srr1),
        id::TBL_RO => Ok(state.tb as u32),
        id::TBU_RO => Ok((state.tb >> 32) as u32),
        id::SPRG0..=id::SPRG7 => {
            let idx = usize::from(spr - id::SPRG0);
            if idx < usize::from(profile.sprg_count) {
                Ok(state.sprg[idx])
            } else {
                Err(illegal_program())
            }
        }
        id::EAR => Ok(state.ear),
        id::PVR => Ok(state.pvr),
        id::IBAT0U..=id::IBAT3L => {
            let offset = usize::from(spr - id::IBAT0U);
            let pair = &state.ibat[offset / 2];
            Ok(if offset.is_multiple_of(2) {
                pair.upper
            } else {
                pair.lower
            })
        }
        id::DBAT0U..=id::DBAT3L => {
            if matches!(profile.mmu_model, MmuModel::Mpc601) {
                return Err(illegal_program());
            }
            let offset = usize::from(spr - id::DBAT0U);
            let pair = &state.dbat[offset / 2];
            Ok(if offset.is_multiple_of(2) {
                pair.upper
            } else {
                pair.lower
            })
        }
        id::IBAT4U..=id::IBAT7L => {
            let offset = usize::from(spr - id::IBAT4U);
            let idx = 4 + offset / 2;
            if idx < standard_bat_pairs(profile) {
                let pair = &state.ibat[idx];
                Ok(if offset.is_multiple_of(2) {
                    pair.upper
                } else {
                    pair.lower
                })
            } else {
                Err(illegal_program())
            }
        }
        id::DBAT4U..=id::DBAT7L => {
            let offset = usize::from(spr - id::DBAT4U);
            let idx = 4 + offset / 2;
            if idx < standard_bat_pairs(profile) {
                let pair = &state.dbat[idx];
                Ok(if offset.is_multiple_of(2) {
                    pair.upper
                } else {
                    pair.lower
                })
            } else {
                Err(illegal_program())
            }
        }
        id::UMMCR0 | id::MMCR0 => Ok(state.mmcr[0]),
        id::UMMCR1 | id::MMCR1 => Ok(state.mmcr[1]),
        id::UPMC1 | id::PMC1 => Ok(state.pmc[0]),
        id::UPMC2 | id::PMC2 => Ok(state.pmc[1]),
        id::UPMC3 | id::PMC3 => Ok(state.pmc[2]),
        id::UPMC4 | id::PMC4 => Ok(state.pmc[3]),
        id::USIA | id::SIA => Ok(state.sia),
        // Unimplemented on MPC750, retained as no-op for 604 boot-code compatibility (MPC750UM p.86).
        id::USDA | id::SDA => Ok(0),
        id::HID0 => Ok(state.hid0),
        id::HID1 => Ok(state.hid1),
        id::IABR => Ok(state.iabr),
        id::DABR => Ok(state.dabr),
        id::L2CR if profile.has_l2cr => Ok(state.l2cr),
        id::L3CR if profile.has_l3cr => Ok(state.l3cr),
        id::ICTC => Ok(state.ictc),
        id::THRM1 => Ok(state.thrm[0]),
        id::THRM2 => Ok(state.thrm[1]),
        id::THRM3 => Ok(state.thrm[2]),
        _ => Err(illegal_program()),
    }
}

/// Writes `value` to logical SPR `spr` for `mtspr`, applying hardware write masks and
/// chip-specific side effects (`MPC750UM Table 2-4`, `Table 2-18`).
pub fn write(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    spr: u16,
    value: u32,
) -> Result<(), Exception> {
    check_supervisor(state, spr)?;

    match spr {
        id::XER => state.xer = value & XER_MASK,
        id::LR => state.lr = value,
        id::CTR => state.ctr = value,
        id::DSISR => state.dsisr = value,
        id::DAR => state.dar = value,
        id::DEC => {
            let old = state.dec;
            state.dec = value;
            if (old & 0x8000_0000) == 0 && (value & 0x8000_0000) != 0 {
                state.dec_pending = true;
            }
        }
        id::SDR1 => state.sdr1 = value,
        id::SRR0 => state.srr0 = value,
        id::SRR1 => state.srr1 = value,
        id::SPRG0..=id::SPRG7 => {
            let idx = usize::from(spr - id::SPRG0);
            if idx < usize::from(profile.sprg_count) {
                state.sprg[idx] = value;
            } else {
                return Err(illegal_program());
            }
        }
        id::EAR => state.ear = value,
        id::TBL_WO => state.tb = (state.tb & 0xFFFF_FFFF_0000_0000) | u64::from(value),
        id::TBU_WO => state.tb = (state.tb & 0x0000_0000_FFFF_FFFF) | (u64::from(value) << 32),
        id::IBAT0U..=id::IBAT3L => {
            let offset = usize::from(spr - id::IBAT0U);
            let pair = &mut state.ibat[offset / 2];
            if offset.is_multiple_of(2) {
                pair.upper = value;
            } else {
                pair.lower = value;
            }
        }
        id::DBAT0U..=id::DBAT3L => {
            if matches!(profile.mmu_model, MmuModel::Mpc601) {
                return Err(illegal_program());
            }
            let offset = usize::from(spr - id::DBAT0U);
            let pair = &mut state.dbat[offset / 2];
            if offset.is_multiple_of(2) {
                pair.upper = value;
            } else {
                pair.lower = value;
            }
        }
        id::IBAT4U..=id::IBAT7L => {
            let offset = usize::from(spr - id::IBAT4U);
            let idx = 4 + offset / 2;
            if idx < standard_bat_pairs(profile) {
                let pair = &mut state.ibat[idx];
                if offset.is_multiple_of(2) {
                    pair.upper = value;
                } else {
                    pair.lower = value;
                }
            } else {
                return Err(illegal_program());
            }
        }
        id::DBAT4U..=id::DBAT7L => {
            let offset = usize::from(spr - id::DBAT4U);
            let idx = 4 + offset / 2;
            if idx < standard_bat_pairs(profile) {
                let pair = &mut state.dbat[idx];
                if offset.is_multiple_of(2) {
                    pair.upper = value;
                } else {
                    pair.lower = value;
                }
            } else {
                return Err(illegal_program());
            }
        }
        id::MMCR0 => state.mmcr[0] = value,
        id::MMCR1 => state.mmcr[1] = value,
        id::PMC1 => state.pmc[0] = value,
        id::PMC2 => state.pmc[1] = value,
        id::PMC3 => state.pmc[2] = value,
        id::PMC4 => state.pmc[3] = value,
        id::SIA => state.sia = value,
        // Unimplemented on MPC750, retained as no-op for 604 boot-code compatibility (MPC750UM p.86).
        id::USDA | id::SDA => {}
        // ICFI and DCFI self-clear immediately after flash invalidation on MPC750 (MPC750UM Table 2-4).
        id::HID0 => state.hid0 = (value & profile.hid0_mask) & !(HID0_ICFI | HID0_DCFI),
        // HID1 reflects read-only PLL_CFG pins; writes are ignored (MPC750UM Table 2-6).
        id::HID1 => {}
        id::IABR => state.iabr = value,
        id::DABR => state.dabr = value,
        // Behavioral L2 model finishes global invalidate immediately so L2IP (bit 31) reads 0.
        id::L2CR if profile.has_l2cr => state.l2cr = value & L2CR_WRITABLE_MASK,
        id::L3CR if profile.has_l3cr => state.l3cr = value,
        id::ICTC => state.ictc = value,
        id::THRM1 => state.thrm[0] = value,
        id::THRM2 => state.thrm[1] = value,
        id::THRM3 => state.thrm[2] = value,
        // Read-only user SPRs reject writes in user mode as privileged and otherwise as illegal.
        id::TBL_RO
        | id::TBU_RO
        | id::UMMCR0
        | id::UMMCR1
        | id::UPMC1
        | id::UPMC2
        | id::UPMC3
        | id::UPMC4
        | id::USIA => {
            if (state.msr & msr::PR) != 0 {
                return Err(privileged_program());
            }
            return Err(illegal_program());
        }
        _ => return Err(illegal_program()),
    }
    Ok(())
}

const fn check_supervisor(state: &Ppc32State, spr: u16) -> Result<(), Exception> {
    if (state.msr & msr::PR) != 0 && (spr & 0x10) != 0 {
        Err(privileged_program())
    } else {
        Ok(())
    }
}

const fn standard_bat_pairs(profile: &Ppc32Profile) -> usize {
    match profile.mmu_model {
        MmuModel::Standard { bat_pairs } => bat_pairs as usize,
        MmuModel::Mpc603 | MmuModel::Mpc601 => 4,
    }
}

const fn illegal_program() -> Exception {
    Exception::Program {
        srr1_flags: program_srr1::ILLEGAL,
    }
}

const fn privileged_program() -> Exception {
    Exception::Program {
        srr1_flags: program_srr1::PRIVILEGED,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ppc::mpc750;
    use crate::ppc::profile::IsaFeatures;

    #[test]
    fn decode_split_spr_field() {
        // LR = 8: lo=8 (01000), hi=0 (00000) -> encoded = 8 << 5 = 256
        assert_eq!(decode_spr_field(8 << 5), id::LR);
        // HID0 = 1008: lo=16 (10000), hi=31 (11111) -> encoded = (16 << 5) | 31
        assert_eq!(decode_spr_field((16 << 5) | 31), id::HID0);
        // DABR = 1013: lo=21 (10101), hi=31 (11111) -> encoded = (21 << 5) | 31
        assert_eq!(decode_spr_field((21 << 5) | 31), id::DABR);
    }

    #[test]
    fn privilege_and_undefined_spr_checks() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        state.msr |= msr::PR;

        // User-mode access to LR succeeds, supervisor SPRs fail as privileged.
        write(&mut state, &mpc750::PROFILE, id::LR, 0x1234_5678).unwrap();
        assert_eq!(read(&state, &mpc750::PROFILE, id::LR), Ok(0x1234_5678));
        assert_eq!(
            read(&state, &mpc750::PROFILE, id::HID0),
            Err(privileged_program())
        );
        assert_eq!(
            write(&mut state, &mpc750::PROFILE, id::DABR, 0),
            Err(privileged_program())
        );
        assert_eq!(
            write(&mut state, &mpc750::PROFILE, id::UPMC1, 0),
            Err(privileged_program())
        );

        // Supervisor mode: undefined SPRs and High BATs on MPC750 raise illegal.
        state.msr &= !msr::PR;
        assert_eq!(read(&state, &mpc750::PROFILE, 999), Err(illegal_program()));
        assert_eq!(
            read(&state, &mpc750::PROFILE, id::IBAT4U),
            Err(illegal_program())
        );
        assert_eq!(
            read(&state, &mpc750::PROFILE, id::L3CR),
            Err(illegal_program())
        );
        assert_eq!(
            write(&mut state, &mpc750::PROFILE, id::PVR, 0),
            Err(illegal_program())
        );
    }

    #[test]
    fn mpc750_hid0_hid1_l2cr_sda_and_timebase_semantics() {
        let hid1_init = mpc750::hid1_from_pll_cfg(0b0100);
        let mut state = Ppc32State::new(&mpc750::PROFILE, hid1_init);

        // HID0 masks reserved bits and auto-clears ICFI/DCFI.
        write(&mut state, &mpc750::PROFILE, id::HID0, 0xFFFF_FFFF).unwrap();
        assert_eq!(state.hid0, mpc750::HID0_MASK & !(HID0_ICFI | HID0_DCFI));

        // HID1 writes are ignored, preserving board straps.
        write(&mut state, &mpc750::PROFILE, id::HID1, 0xDEAD_BEEF).unwrap();
        assert_eq!(read(&state, &mpc750::PROFILE, id::HID1), Ok(hid1_init));

        // L2CR clears reserved bits and L2IP (bit 31).
        write(&mut state, &mpc750::PROFILE, id::L2CR, 0xFFFF_FFFF).unwrap();
        assert_eq!(state.l2cr, L2CR_WRITABLE_MASK);

        // SDA / USDA are no-ops for 604 compatibility.
        write(&mut state, &mpc750::PROFILE, id::SDA, 0x1234).unwrap();
        assert_eq!(read(&state, &mpc750::PROFILE, id::SDA), Ok(0));
        assert_eq!(read(&state, &mpc750::PROFILE, id::USDA), Ok(0));

        // Timebase write (284/285) and read (268/269 + mftb).
        write(&mut state, &mpc750::PROFILE, id::TBU_WO, 0x0123_4567).unwrap();
        write(&mut state, &mpc750::PROFILE, id::TBL_WO, 0x89AB_CDEF).unwrap();
        assert_eq!(read_tbr(&state, id::TBU_RO), Ok(0x0123_4567));
        assert_eq!(read_tbr(&state, id::TBL_RO), Ok(0x89AB_CDEF));
        assert_eq!(read(&state, &mpc750::PROFILE, id::TBL_RO), Ok(0x89AB_CDEF));

        // Writing DEC latches dec_pending only on a 0 -> 1 MSB transition.
        state.dec = 0xFFFF_FFFF;
        state.dec_pending = false;
        write(&mut state, &mpc750::PROFILE, id::DEC, 0x8000_0001).unwrap();
        assert!(!state.dec_pending);
        write(&mut state, &mpc750::PROFILE, id::DEC, 0x0000_0010).unwrap();
        assert!(!state.dec_pending);
        write(&mut state, &mpc750::PROFILE, id::DEC, 0x8000_0000).unwrap();
        assert!(state.dec_pending);
    }

    #[test]
    fn profile_gates_high_bats_sprg4_7_and_l3cr() {
        let g4_7455 = Ppc32Profile {
            name: "synthetic-7455",
            pvr: 0x8001_0201,
            isa: IsaFeatures::GRAPHICS_OPT,
            mmu_model: MmuModel::Standard { bat_pairs: 8 },
            cache_line_size: 32,
            sprg_count: 8,
            has_l2cr: true,
            has_l3cr: true,
            hid0_mask: mpc750::HID0_MASK,
            reset_vector: 0xFFF0_0100,
        };
        let mut state = Ppc32State::new(&g4_7455, 0);
        write(&mut state, &g4_7455, id::IBAT7L, 0xABCD_0002).unwrap();
        assert_eq!(read(&state, &g4_7455, id::IBAT7L), Ok(0xABCD_0002));
        write(&mut state, &g4_7455, id::SPRG7, 0x55AA_1122).unwrap();
        assert_eq!(read(&state, &g4_7455, id::SPRG7), Ok(0x55AA_1122));
        write(&mut state, &g4_7455, id::L3CR, 0x8000_0000).unwrap();
        assert_eq!(read(&state, &g4_7455, id::L3CR), Ok(0x8000_0000));
    }
}
