//! Static microarchitectural profiles for 32-bit `PowerPC` models.

/// Optional ISA feature bitmask supported by a 32-bit `PowerPC` model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IsaFeatures(u32);

impl IsaFeatures {
    pub const NONE: Self = Self(0);
    /// Optional graphics/FP group: `fres`, `frsqrte`, `fsel`, `stfiwx` (`MPCFPE32B`).
    pub const GRAPHICS_OPT: Self = Self(1 << 0);
    /// Optional floating-point square root instructions (`fsqrt`, `fsqrts`).
    pub const FSQRT: Self = Self(1 << 1);
    // TODO: add AltiVec/VMX feature flag when implementing MPC7400+ models.
    /// Software TLB load instructions (`tlbld`, `tlbli`, `MPC603`/`603e`).
    pub const SOFT_TLB_603: Self = Self(1 << 3);
    /// Legacy `POWER1` instructions and `MQ` register supported by `MPC601`.
    pub const POWER_601: Self = Self(1 << 4);

    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    pub const fn contains(self, flag: Self) -> bool {
        (self.0 & flag.0) == flag.0
    }

    pub const fn bits(self) -> u32 {
        self.0
    }
}

/// 32-bit `PowerPC` MMU and BAT architectural variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MmuModel {
    /// Split IBAT/DBAT (`bat_pairs` = 4 on 604/750/7400, 8 on 7450+) with hardware HTAB walk.
    Standard { bat_pairs: u8 },
    /// Split 4-pair BAT with software TLB miss exceptions (`MPC603`/`603e`).
    Mpc603,
    /// 4-pair unified 601 BAT, `SR[T]=1` direct-store / `BUID=0x07F`, and hardware HTAB walk.
    Mpc601,
}

/// Immutable hardware specification for a 32-bit `PowerPC` chip model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ppc32Profile {
    pub name: &'static str,
    pub pvr: u32,
    pub isa: IsaFeatures,
    pub mmu_model: MmuModel,
    pub cache_line_size: u8,
    /// Number of implemented `SPRG` registers (`4` on 750/7400, `8` on 7450+).
    pub sprg_count: u8,
    pub has_l2cr: bool,
    pub has_l3cr: bool,
    /// Mask of implemented bits in `HID0` (reserved bits clear to `0`).
    pub hid0_mask: u32,
    pub reset_vector: u32,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isa_features_bitmask_ops() {
        let features = IsaFeatures::GRAPHICS_OPT.union(IsaFeatures::FSQRT);
        assert!(features.contains(IsaFeatures::GRAPHICS_OPT));
        assert!(features.contains(IsaFeatures::FSQRT));
        assert!(!features.contains(IsaFeatures::POWER_601));
        assert!(!IsaFeatures::NONE.contains(IsaFeatures::FSQRT));
    }
}
