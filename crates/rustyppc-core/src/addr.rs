//! Effective and physical address types and non-empty address ranges.

use core::fmt;

/// Byte shift for standard 4 KiB PowerPC pages.
const PAGE_SHIFT: u32 = 12;
const PAGE_MASK: u64 = (1 << PAGE_SHIFT) - 1;

/// CPU effective (virtual) address prior to MMU translation.
///
/// Stored as `u64` to support both 32-bit and 64-bit PowerPC cores without
/// changing cross-crate signatures; 32-bit cores use the low 32 bits.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct EffAddr(pub u64);

impl EffAddr {
    pub const fn new(raw: u64) -> Self {
        Self(raw)
    }

    pub const fn from_u32(raw: u32) -> Self {
        Self(raw as u64)
    }

    pub const fn raw(self) -> u64 {
        self.0
    }

    /// Truncates to the low 32 bits for 32-bit PowerPC effective addressing.
    pub const fn as_u32(self) -> u32 {
        self.0 as u32
    }

    pub const fn wrapping_add(self, offset: u64) -> Self {
        Self(self.0.wrapping_add(offset))
    }

    /// Adds `offset` with 32-bit modular wrap-around, clearing the upper 32 bits.
    pub const fn wrapping_add_u32(self, offset: u32) -> Self {
        Self((self.0 as u32).wrapping_add(offset) as u64)
    }

    /// Returns whether the address is aligned to `align`, which must be a power of two.
    pub const fn is_aligned(self, align: u64) -> bool {
        debug_assert!(align.is_power_of_two());
        (self.0 & (align - 1)) == 0
    }

    /// Rounds down to the nearest multiple of `align`, which must be a power of two.
    pub const fn align_down(self, align: u64) -> Self {
        debug_assert!(align.is_power_of_two());
        Self(self.0 & !(align - 1))
    }

    /// Returns the 4 KiB page index (`raw >> 12`).
    pub const fn page_index(self) -> u64 {
        self.0 >> PAGE_SHIFT
    }

    /// Returns the byte offset within its 4 KiB page (`raw & 0xFFF`).
    pub const fn page_offset(self) -> u64 {
        self.0 & PAGE_MASK
    }
}

impl fmt::Debug for EffAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "EffAddr({:#x})", self.0)
    }
}

impl fmt::Display for EffAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:#x}", self.0)
    }
}

impl fmt::LowerHex for EffAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::LowerHex::fmt(&self.0, f)
    }
}

impl fmt::UpperHex for EffAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::UpperHex::fmt(&self.0, f)
    }
}

/// Physical bus address after MMU translation (or in real mode).
///
/// Stored as `u64` to avoid `0xFFFF_FFFF + 1` range-end overflow on 32-bit buses
/// and to accommodate wider physical address spaces.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct PhysAddr(pub u64);

impl PhysAddr {
    pub const fn new(raw: u64) -> Self {
        Self(raw)
    }

    pub const fn from_u32(raw: u32) -> Self {
        Self(raw as u64)
    }

    pub const fn raw(self) -> u64 {
        self.0
    }

    /// Truncates to the low 32 bits for 32-bit physical buses.
    pub const fn as_u32(self) -> u32 {
        self.0 as u32
    }

    pub const fn checked_add(self, offset: u64) -> Option<Self> {
        match self.0.checked_add(offset) {
            Some(addr) => Some(Self(addr)),
            None => None,
        }
    }

    /// Returns whether the address is aligned to `align`, which must be a power of two.
    pub const fn is_aligned(self, align: u64) -> bool {
        debug_assert!(align.is_power_of_two());
        (self.0 & (align - 1)) == 0
    }

    /// Rounds down to the nearest multiple of `align`, which must be a power of two.
    pub const fn align_down(self, align: u64) -> Self {
        debug_assert!(align.is_power_of_two());
        Self(self.0 & !(align - 1))
    }

    /// Returns the 4 KiB page index (`raw >> 12`).
    pub const fn page_index(self) -> u64 {
        self.0 >> PAGE_SHIFT
    }

    /// Returns the byte offset within its 4 KiB page (`raw & 0xFFF`).
    pub const fn page_offset(self) -> u64 {
        self.0 & PAGE_MASK
    }
}

impl fmt::Debug for PhysAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "PhysAddr({:#x})", self.0)
    }
}

impl fmt::Display for PhysAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:#x}", self.0)
    }
}

impl fmt::LowerHex for PhysAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::LowerHex::fmt(&self.0, f)
    }
}

impl fmt::UpperHex for PhysAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::UpperHex::fmt(&self.0, f)
    }
}

/// Non-empty, overflow-checked address interval `[start, start + size - 1]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AddrRange {
    start: u64,
    size: u64,
}

impl AddrRange {
    /// Constructs a range starting at `start` with `size` bytes.
    ///
    /// Returns `None` if `size == 0` or `start + (size - 1)` overflows `u64::MAX`.
    pub const fn new(start: u64, size: u64) -> Option<Self> {
        if size == 0 {
            return None;
        }
        if start.checked_add(size - 1).is_none() {
            return None;
        }
        Some(Self { start, size })
    }

    /// Constructs a range spanning `start..=last`.
    ///
    /// Returns `None` if `last < start` or if the full 64-bit space `0..=u64::MAX`
    /// is requested (whose `2^64` byte length cannot fit in `u64`).
    pub const fn from_inclusive(start: u64, last: u64) -> Option<Self> {
        if last < start {
            return None;
        }
        let Some(size) = (last - start).checked_add(1) else {
            return None;
        };
        Some(Self { start, size })
    }

    pub const fn start(self) -> u64 {
        self.start
    }

    pub const fn size(self) -> u64 {
        self.size
    }

    /// Inclusive upper bound (`start + size - 1`), guaranteed not to overflow.
    pub const fn last(self) -> u64 {
        self.start + (self.size - 1)
    }

    pub const fn contains(self, addr: u64) -> bool {
        addr >= self.start && addr <= self.last()
    }

    pub const fn contains_range(self, other: Self) -> bool {
        other.start >= self.start && other.last() <= self.last()
    }

    pub const fn overlaps(self, other: Self) -> bool {
        self.start <= other.last() && other.start <= self.last()
    }

    /// Returns `addr - start` if `addr` lies within this range.
    pub const fn offset_of(self, addr: u64) -> Option<u64> {
        if self.contains(addr) {
            Some(addr - self.start)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eff_addr_wrapping_and_page_helpers() {
        let ea = EffAddr::from_u32(0xFFFF_FFF0);
        assert_eq!(ea.wrapping_add_u32(0x20), EffAddr::from_u32(0x10));
        assert_eq!(ea.page_index(), 0x000F_FFFF);
        assert_eq!(ea.page_offset(), 0xFF0);
        assert!(ea.is_aligned(16));
        assert!(!ea.is_aligned(32));
        assert_eq!(ea.align_down(32), EffAddr::from_u32(0xFFFF_FFE0));
    }

    #[test]
    fn phys_addr_formatting_and_checked_add() {
        let pa = PhysAddr::from_u32(0xFFF0_0100);
        assert_eq!(format!("{pa}"), "0xfff00100");
        assert_eq!(format!("{pa:?}"), "PhysAddr(0xfff00100)");
        assert_eq!(format!("{pa:#X}"), "0xFFF00100");
        assert_eq!(pa.checked_add(0x100), Some(PhysAddr::new(0xFFF0_0200)));
        assert_eq!(PhysAddr::new(u64::MAX).checked_add(1), None);
    }

    #[test]
    fn addr_range_invariants_and_boundaries() {
        assert_eq!(AddrRange::new(0x1000, 0), None);
        assert_eq!(AddrRange::new(u64::MAX, 2), None);
        assert_eq!(AddrRange::from_inclusive(0x2000, 0x1000), None);
        assert_eq!(AddrRange::from_inclusive(0, u64::MAX), None);

        let top_byte = AddrRange::new(u64::MAX, 1).unwrap();
        assert_eq!(top_byte.last(), u64::MAX);
        assert!(top_byte.contains(u64::MAX));
        assert_eq!(top_byte.offset_of(u64::MAX), Some(0));

        // 4 MiB Old World ROM window at top of 32-bit space does not overflow.
        let rom = AddrRange::from_inclusive(0xFFC0_0000, 0xFFFF_FFFF).unwrap();
        assert_eq!(rom.size(), 0x0040_0000);
        assert_eq!(rom.last(), 0xFFFF_FFFF);
        assert!(rom.contains(0xFFF0_0100));
        assert_eq!(rom.offset_of(0xFFF0_0100), Some(0x0030_0100));
        assert!(!rom.contains(0x1_0000_0000));
    }

    #[test]
    fn addr_range_overlap_and_containment() {
        let a = AddrRange::new(0x8000_0000, 0x1000).unwrap();
        let b = AddrRange::new(0x8000_0FFF, 0x100).unwrap();
        let c = AddrRange::new(0x8000_1000, 0x100).unwrap();
        let inner = AddrRange::new(0x8000_0100, 0x200).unwrap();

        assert!(a.overlaps(b));
        assert!(!a.overlaps(c));
        assert!(a.contains_range(inner));
        assert!(!a.contains_range(b));
    }
}
