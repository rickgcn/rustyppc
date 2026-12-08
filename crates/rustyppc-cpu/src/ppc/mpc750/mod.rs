//! `MPC750` (G3) processor profile and chip-specific register constants (`MPC750UM`).

use crate::ppc::profile::{IsaFeatures, MmuModel, Ppc32Profile};

/// `PVR` for `MPC750` Rev 2.2 (Arthur).
pub const PVR_REV_2_2: u32 = 0x0008_0202;

/// Mask of implemented `HID0` bits (`MPC750UM Table 2-4`).
///
/// Clears reserved bits 5, 12..=14, 27, and 30 (MSB-0 numbering).
pub const HID0_MASK: u32 = 0xFBF1_FFED;

/// Baseline `MPC750` microarchitectural profile (`MPC750UM`).
pub const PROFILE: Ppc32Profile = Ppc32Profile {
    name: "MPC750",
    pvr: PVR_REV_2_2,
    isa: IsaFeatures::GRAPHICS_OPT,
    mmu_model: MmuModel::Standard { bat_pairs: 4 },
    cache_line_size: 32,
    sprg_count: 4,
    has_l2cr: true,
    has_l3cr: false,
    hid0_mask: HID0_MASK,
    reset_vector: 0xFFF0_0100,
};

/// Encodes 4-bit `PLL_CFG[0..3]` board straps into `HID1` bits `0..3` (MSB-0, `MPC750UM §2.1.2.3`).
pub const fn hid1_from_pll_cfg(pll_cfg: u8) -> u32 {
    ((pll_cfg & 0x0F) as u32) << 28
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hid0_reserved_bits_are_clear() {
        // MSB-0 bit n maps to LSB-0 bit (31 - n).
        for reserved_msb0 in [5u32, 12, 13, 14, 27, 30] {
            let bit = 1u32 << (31 - reserved_msb0);
            assert_eq!(
                HID0_MASK & bit,
                0,
                "MSB-0 bit {reserved_msb0} must be reserved"
            );
        }
        // Spot-check implemented bits: EMCP(0), DOZE(8), NAP(9), NHR(15), ICE(16), DCE(17), NOOPTI(31).
        for impl_msb0 in [0u32, 8, 9, 15, 16, 17, 31] {
            let bit = 1u32 << (31 - impl_msb0);
            assert_ne!(
                HID0_MASK & bit,
                0,
                "MSB-0 bit {impl_msb0} must be implemented"
            );
        }
    }

    #[test]
    fn hid1_pll_encoding() {
        assert_eq!(hid1_from_pll_cfg(0b1010), 0xA000_0000);
        assert_eq!(hid1_from_pll_cfg(0xFF), 0xF000_0000);
    }
}
