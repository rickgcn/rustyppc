//! Scalar bus transfer widths and byte-order encoding helpers.

/// Width of a single scalar bus or MMIO transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum AccessSize {
    U8 = 1,
    U16 = 2,
    U32 = 4,
    U64 = 8,
}

impl AccessSize {
    pub const fn byte_len(self) -> usize {
        self as usize
    }

    pub const fn bit_width(self) -> u32 {
        (self as u32) * 8
    }

    /// Bitmask covering the valid low bits for this transfer width.
    pub const fn mask(self) -> u64 {
        match self {
            Self::U8 => 0x0000_0000_0000_00FF,
            Self::U16 => 0x0000_0000_0000_FFFF,
            Self::U32 => 0x0000_0000_FFFF_FFFF,
            Self::U64 => 0xFFFF_FFFF_FFFF_FFFF,
        }
    }

    pub const fn from_byte_len(len: usize) -> Option<Self> {
        match len {
            1 => Some(Self::U8),
            2 => Some(Self::U16),
            4 => Some(Self::U32),
            8 => Some(Self::U64),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Endian {
    Big,
    Little,
}

/// Decodes `size` bytes from `src` in big-endian order into the low bits of a `u64`.
///
/// # Panics
///
/// Panics if `src.len() < size.byte_len()`.
pub fn read_be(src: &[u8], size: AccessSize) -> u64 {
    match size {
        AccessSize::U8 => u64::from(src[0]),
        AccessSize::U16 => u64::from(u16::from_be_bytes([src[0], src[1]])),
        AccessSize::U32 => u64::from(u32::from_be_bytes([src[0], src[1], src[2], src[3]])),
        AccessSize::U64 => u64::from_be_bytes([
            src[0], src[1], src[2], src[3], src[4], src[5], src[6], src[7],
        ]),
    }
}

/// Encodes the low `size` bytes of `val` into `dst` in big-endian order.
///
/// # Panics
///
/// Panics if `dst.len() < size.byte_len()`.
pub fn write_be(dst: &mut [u8], size: AccessSize, val: u64) {
    match size {
        AccessSize::U8 => dst[0] = val as u8,
        AccessSize::U16 => dst[..2].copy_from_slice(&(val as u16).to_be_bytes()),
        AccessSize::U32 => dst[..4].copy_from_slice(&(val as u32).to_be_bytes()),
        AccessSize::U64 => dst[..8].copy_from_slice(&val.to_be_bytes()),
    }
}

/// Decodes `size` bytes from `src` in little-endian order into the low bits of a `u64`.
///
/// # Panics
///
/// Panics if `src.len() < size.byte_len()`.
pub fn read_le(src: &[u8], size: AccessSize) -> u64 {
    match size {
        AccessSize::U8 => u64::from(src[0]),
        AccessSize::U16 => u64::from(u16::from_le_bytes([src[0], src[1]])),
        AccessSize::U32 => u64::from(u32::from_le_bytes([src[0], src[1], src[2], src[3]])),
        AccessSize::U64 => u64::from_le_bytes([
            src[0], src[1], src[2], src[3], src[4], src[5], src[6], src[7],
        ]),
    }
}

/// Encodes the low `size` bytes of `val` into `dst` in little-endian order.
///
/// # Panics
///
/// Panics if `dst.len() < size.byte_len()`.
pub fn write_le(dst: &mut [u8], size: AccessSize, val: u64) {
    match size {
        AccessSize::U8 => dst[0] = val as u8,
        AccessSize::U16 => dst[..2].copy_from_slice(&(val as u16).to_le_bytes()),
        AccessSize::U32 => dst[..4].copy_from_slice(&(val as u32).to_le_bytes()),
        AccessSize::U64 => dst[..8].copy_from_slice(&val.to_le_bytes()),
    }
}

/// Reverses the byte order of the low `size` bytes of `val`, zeroing unused high bytes.
pub const fn swap_for_size(val: u64, size: AccessSize) -> u64 {
    match size {
        AccessSize::U8 => val & 0xFF,
        AccessSize::U16 => (val as u16).swap_bytes() as u64,
        AccessSize::U32 => (val as u32).swap_bytes() as u64,
        AccessSize::U64 => val.swap_bytes(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn access_size_properties() {
        assert_eq!(AccessSize::U8.byte_len(), 1);
        assert_eq!(AccessSize::U16.bit_width(), 16);
        assert_eq!(AccessSize::U32.mask(), 0xFFFF_FFFF);
        assert_eq!(AccessSize::from_byte_len(4), Some(AccessSize::U32));
        assert_eq!(AccessSize::from_byte_len(3), None);
    }

    #[test]
    fn big_and_little_endian_roundtrip() {
        let mut buf = [0u8; 8];

        write_be(&mut buf, AccessSize::U16, 0xDEAD_1234);
        assert_eq!(&buf[..2], &[0x12, 0x34]);
        assert_eq!(read_be(&buf, AccessSize::U16), 0x1234);

        write_le(&mut buf, AccessSize::U32, 0xAABB_CCDD);
        assert_eq!(&buf[..4], &[0xDD, 0xCC, 0xBB, 0xAA]);
        assert_eq!(read_le(&buf, AccessSize::U32), 0xAABB_CCDD);

        write_be(&mut buf, AccessSize::U64, 0x0123_4567_89AB_CDEF);
        assert_eq!(read_be(&buf, AccessSize::U64), 0x0123_4567_89AB_CDEF);
        assert_eq!(read_le(&buf, AccessSize::U64), 0xEFCD_AB89_6745_2301);
    }

    #[test]
    fn swap_for_size_masks_upper_bits() {
        assert_eq!(swap_for_size(0xFFFF_1234, AccessSize::U8), 0x34);
        assert_eq!(swap_for_size(0xFFFF_1234, AccessSize::U16), 0x3412);
        assert_eq!(
            swap_for_size(0xFFFF_0000_1234_5678, AccessSize::U32),
            0x7856_3412
        );
        assert_eq!(
            swap_for_size(0x0123_4567_89AB_CDEF, AccessSize::U64),
            0xEFCD_AB89_6745_2301
        );
    }
}
