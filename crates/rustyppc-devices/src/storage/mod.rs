//! Bus-agnostic block storage backend contract ([`BlockBackend`]) and ATA/ATAPI storage devices.
//!
//! Shared by ATA/ATAPI, future SCSI, and floppy controllers without coupling hardware models
//! to host filesystem I/O or container formats.

pub mod apple_ide;
pub mod ata;
pub mod atapi;
pub mod mesh;
pub mod scsi;
pub mod swim3;

use std::fmt;

/// Failure returned by a [`BlockBackend`] read, write, or flush operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlockError {
    /// Requested byte range exceeds the medium's capacity or overflows `u64`.
    OutOfBounds,
    /// Write attempted against a read-only medium (such as a CD-ROM or write-protected image).
    ReadOnly,
    /// Underlying host storage reported an I/O failure.
    Io,
}

impl fmt::Display for BlockError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::OutOfBounds => f.write_str("block access out of bounds"),
            Self::ReadOnly => f.write_str("medium is read-only"),
            Self::Io => f.write_str("host storage I/O error"),
        }
    }
}

impl std::error::Error for BlockError {}

pub type BlockResult<T> = Result<T, BlockError>;

/// Synchronous random-access block medium consumed by emulated storage devices.
///
/// Byte offsets and transfer lengths are typically sector-aligned multiples of
/// [`Self::sector_size`], though implementations must accept any in-bounds byte slice.
pub trait BlockBackend: Send {
    /// Total addressable medium capacity in bytes.
    fn size_bytes(&self) -> u64;

    /// Native logical sector size in bytes (`512` for ATA disks, `2048` for CD-ROMs).
    fn sector_size(&self) -> u32;

    /// Returns `true` when writes are rejected with [`BlockError::ReadOnly`].
    fn is_read_only(&self) -> bool;

    /// Reads `dst.len()` bytes starting at byte offset `offset`.
    fn read_at(&mut self, offset: u64, dst: &mut [u8]) -> BlockResult<()>;

    /// Writes `src.len()` bytes starting at byte offset `offset`.
    fn write_at(&mut self, offset: u64, src: &[u8]) -> BlockResult<()>;

    /// Flushes buffered writes to the host backing store.
    fn flush(&mut self) -> BlockResult<()>;
}

/// In-memory [`BlockBackend`] used for synthetic tests and volatile RAM disks.
#[derive(Debug, Clone)]
pub struct MemoryBlock {
    data: Vec<u8>,
    sector_size: u32,
    read_only: bool,
}

impl MemoryBlock {
    /// Allocates a zero-initialized in-memory block store of `size_bytes` bytes.
    ///
    /// # Panics
    ///
    /// Panics if `sector_size` is zero.
    pub fn new(size_bytes: usize, sector_size: u32, read_only: bool) -> Self {
        assert!(sector_size > 0, "sector_size must be non-zero");
        Self {
            data: vec![0; size_bytes],
            sector_size,
            read_only,
        }
    }

    /// Wraps an existing byte buffer as an in-memory block store.
    ///
    /// # Panics
    ///
    /// Panics if `sector_size` is zero.
    pub fn from_bytes(data: Vec<u8>, sector_size: u32, read_only: bool) -> Self {
        assert!(sector_size > 0, "sector_size must be non-zero");
        Self {
            data,
            sector_size,
            read_only,
        }
    }

    pub fn as_slice(&self) -> &[u8] {
        &self.data
    }

    fn checked_range(&self, offset: u64, len: usize) -> BlockResult<std::ops::Range<usize>> {
        let start = usize::try_from(offset).map_err(|_| BlockError::OutOfBounds)?;
        let end = start.checked_add(len).ok_or(BlockError::OutOfBounds)?;
        if end > self.data.len() {
            return Err(BlockError::OutOfBounds);
        }
        Ok(start..end)
    }
}

impl BlockBackend for MemoryBlock {
    fn size_bytes(&self) -> u64 {
        self.data.len() as u64
    }

    fn sector_size(&self) -> u32 {
        self.sector_size
    }

    fn is_read_only(&self) -> bool {
        self.read_only
    }

    fn read_at(&mut self, offset: u64, dst: &mut [u8]) -> BlockResult<()> {
        let range = self.checked_range(offset, dst.len())?;
        dst.copy_from_slice(&self.data[range]);
        Ok(())
    }

    fn write_at(&mut self, offset: u64, src: &[u8]) -> BlockResult<()> {
        if self.read_only {
            return Err(BlockError::ReadOnly);
        }
        let range = self.checked_range(offset, src.len())?;
        self.data[range].copy_from_slice(src);
        Ok(())
    }

    fn flush(&mut self) -> BlockResult<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn memory_block_enforces_bounds_and_read_only_policy() {
        let mut rw = MemoryBlock::new(1024, 512, false);
        assert_eq!(rw.size_bytes(), 1024);
        assert_eq!(rw.sector_size(), 512);
        assert!(!rw.is_read_only());

        rw.write_at(512, &[0xDE, 0xAD, 0xBE, 0xEF]).unwrap();
        let mut buf = [0u8; 4];
        rw.read_at(512, &mut buf).unwrap();
        assert_eq!(buf, [0xDE, 0xAD, 0xBE, 0xEF]);
        rw.flush().unwrap();

        assert_eq!(rw.read_at(1022, &mut buf), Err(BlockError::OutOfBounds));
        assert_eq!(rw.write_at(1022, &buf), Err(BlockError::OutOfBounds));
        assert_eq!(rw.read_at(u64::MAX, &mut buf), Err(BlockError::OutOfBounds));

        let mut ro = MemoryBlock::from_bytes(vec![0x5A; 2048], 2048, true);
        assert!(ro.is_read_only());
        assert_eq!(ro.write_at(0, &[1, 2, 3, 4]), Err(BlockError::ReadOnly));
        ro.read_at(0, &mut buf).unwrap();
        assert_eq!(buf, [0x5A; 4]);
    }
}
