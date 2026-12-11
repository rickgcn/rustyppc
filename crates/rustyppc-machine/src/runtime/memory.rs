//! Thread-safe guest RAM backing store with 4 KiB dirty-page tracking.
//!
//! Storing guest bytes in `AtomicU8` cells lets CPU paths and shared `Arc<dyn DmaBus>`
//! devices (DBDMA, PCI bus masters, display scanout) access physical RAM concurrently
//! without `unsafe` code or coarse locks.

use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::{BusFault, BusResult, DmaBus};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

/// Granularity in bytes tracked by the [`GuestMemory`] dirty-page bitmap.
pub const DIRTY_PAGE_SIZE: usize = 4096;

/// Contiguous guest physical RAM buffer with an atomic 4 KiB dirty-page bitmap.
#[derive(Debug)]
pub struct GuestMemory {
    snapshot_id: &'static str,
    bytes: Box<[AtomicU8]>,
    dirty_words: Box<[AtomicU64]>,
    dma_dirty_any: AtomicBool,
    dma_dirty_words: Box<[AtomicU64]>,
    page_count: usize,
}

impl GuestMemory {
    /// Allocates a zero-initialized guest RAM buffer of `size_bytes` bytes.
    pub fn new(size_bytes: usize) -> Self {
        Self::with_snapshot_id("machine.ram", size_bytes)
    }

    /// Allocates a zero-initialized buffer identified by `snapshot_id` (e.g. VRAM or SRAM).
    pub fn with_snapshot_id(snapshot_id: &'static str, size_bytes: usize) -> Self {
        let mut bytes = Vec::with_capacity(size_bytes);
        bytes.resize_with(size_bytes, || AtomicU8::new(0));
        let page_count = size_bytes.div_ceil(DIRTY_PAGE_SIZE);
        let word_count = page_count.div_ceil(64);
        let mut dirty_words = Vec::with_capacity(word_count);
        dirty_words.resize_with(word_count, || AtomicU64::new(0));
        let mut dma_dirty_words = Vec::with_capacity(word_count);
        dma_dirty_words.resize_with(word_count, || AtomicU64::new(0));
        Self {
            snapshot_id,
            bytes: bytes.into_boxed_slice(),
            dirty_words: dirty_words.into_boxed_slice(),
            dma_dirty_any: AtomicBool::new(false),
            dma_dirty_words: dma_dirty_words.into_boxed_slice(),
            page_count,
        }
    }

    pub fn len(&self) -> usize {
        self.bytes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.bytes.is_empty()
    }

    pub fn page_count(&self) -> usize {
        self.page_count
    }

    /// Returns a read-only view of the backing atomic RAM byte slice (for single-threaded JIT
    /// fast-path access without requiring `unsafe` in board crates).
    #[inline(always)]
    pub fn raw_atomic_slice(&self) -> &[AtomicU8] {
        &self.bytes
    }

    /// Returns `true` if any DMA write touched RAM since the last [`Self::take_dma_dirty_pages`].
    #[inline(always)]
    pub fn has_dma_dirty(&self) -> bool {
        self.dma_dirty_any.load(Ordering::Relaxed)
    }

    /// Drains all 4 KiB physical page indices written by [`DmaBus::write_bytes`] since the last call.
    pub fn take_dma_dirty_pages(&self) -> Vec<usize> {
        if !self.dma_dirty_any.swap(false, Ordering::AcqRel) {
            return Vec::new();
        }
        let mut out = Vec::new();
        for (word_idx, atom) in self.dma_dirty_words.iter().enumerate() {
            let mut bits = atom.swap(0, Ordering::Relaxed);
            while bits != 0 {
                let tz = bits.trailing_zeros() as usize;
                let page = word_idx * 64 + tz;
                if page < self.page_count {
                    out.push(page);
                }
                bits &= bits - 1;
            }
        }
        out
    }

    /// Copies bytes starting at `offset` into `dst`, returning [`BusFault::Unmapped`] if out of bounds.
    pub fn read_slice(&self, offset: usize, dst: &mut [u8]) -> BusResult<()> {
        let slice = self.checked_subslice(offset, dst.len())?;
        for (dst_byte, src_atom) in dst.iter_mut().zip(slice.iter()) {
            *dst_byte = src_atom.load(Ordering::Relaxed);
        }
        Ok(())
    }

    /// Copies `src` into guest RAM starting at `offset` and marks all touched 4 KiB pages dirty.
    pub fn write_slice(&self, offset: usize, src: &[u8]) -> BusResult<()> {
        let slice = self.checked_subslice(offset, src.len())?;
        for (dst_atom, &src_byte) in slice.iter().zip(src.iter()) {
            dst_atom.store(src_byte, Ordering::Relaxed);
        }
        if !src.is_empty() {
            self.mark_range_dirty(offset, src.len());
        }
        Ok(())
    }

    /// Reads a single byte at byte offset `offset`.
    #[inline(always)]
    pub fn read_u8_at(&self, offset: usize) -> BusResult<u8> {
        let cell = self.bytes.get(offset).ok_or(BusFault::Unmapped)?;
        Ok(cell.load(Ordering::Relaxed))
    }

    /// Reads a big-endian `u16` at byte offset `offset`.
    #[inline(always)]
    pub fn read_u16_be_at(&self, offset: usize) -> BusResult<u16> {
        let Some(s) = self.bytes.get(offset..).and_then(|tail| tail.get(..2)) else {
            return Err(BusFault::Unmapped);
        };
        Ok(u16::from_be_bytes([
            s[0].load(Ordering::Relaxed),
            s[1].load(Ordering::Relaxed),
        ]))
    }

    /// Reads a big-endian `u32` at byte offset `offset`.
    #[inline(always)]
    pub fn read_u32_be_at(&self, offset: usize) -> BusResult<u32> {
        let Some(s) = self.bytes.get(offset..).and_then(|tail| tail.get(..4)) else {
            return Err(BusFault::Unmapped);
        };
        Ok(u32::from_be_bytes([
            s[0].load(Ordering::Relaxed),
            s[1].load(Ordering::Relaxed),
            s[2].load(Ordering::Relaxed),
            s[3].load(Ordering::Relaxed),
        ]))
    }

    /// Reads a big-endian `u64` at byte offset `offset`.
    #[inline(always)]
    pub fn read_u64_be_at(&self, offset: usize) -> BusResult<u64> {
        let Some(s) = self.bytes.get(offset..).and_then(|tail| tail.get(..8)) else {
            return Err(BusFault::Unmapped);
        };
        Ok(u64::from_be_bytes([
            s[0].load(Ordering::Relaxed),
            s[1].load(Ordering::Relaxed),
            s[2].load(Ordering::Relaxed),
            s[3].load(Ordering::Relaxed),
            s[4].load(Ordering::Relaxed),
            s[5].load(Ordering::Relaxed),
            s[6].load(Ordering::Relaxed),
            s[7].load(Ordering::Relaxed),
        ]))
    }

    /// Writes a single byte at byte offset `offset` and marks its 4 KiB page dirty.
    #[inline(always)]
    pub fn write_u8_at(&self, offset: usize, val: u8) -> BusResult<()> {
        let cell = self.bytes.get(offset).ok_or(BusFault::Unmapped)?;
        cell.store(val, Ordering::Relaxed);
        self.mark_page_dirty(offset >> 12);
        Ok(())
    }

    /// Writes a big-endian `u16` at byte offset `offset` and marks touched 4 KiB pages dirty.
    #[inline(always)]
    pub fn write_u16_be_at(&self, offset: usize, val: u16) -> BusResult<()> {
        let Some(s) = self.bytes.get(offset..).and_then(|tail| tail.get(..2)) else {
            return Err(BusFault::Unmapped);
        };
        let [b0, b1] = val.to_be_bytes();
        s[0].store(b0, Ordering::Relaxed);
        s[1].store(b1, Ordering::Relaxed);
        let p0 = offset >> 12;
        self.mark_page_dirty(p0);
        let p1 = (offset + 1) >> 12;
        if p1 != p0 {
            self.mark_page_dirty(p1);
        }
        Ok(())
    }

    /// Writes a big-endian `u32` at byte offset `offset` and marks touched 4 KiB pages dirty.
    #[inline(always)]
    pub fn write_u32_be_at(&self, offset: usize, val: u32) -> BusResult<()> {
        let Some(s) = self.bytes.get(offset..).and_then(|tail| tail.get(..4)) else {
            return Err(BusFault::Unmapped);
        };
        let [b0, b1, b2, b3] = val.to_be_bytes();
        s[0].store(b0, Ordering::Relaxed);
        s[1].store(b1, Ordering::Relaxed);
        s[2].store(b2, Ordering::Relaxed);
        s[3].store(b3, Ordering::Relaxed);
        let p0 = offset >> 12;
        self.mark_page_dirty(p0);
        let p1 = (offset + 3) >> 12;
        if p1 != p0 {
            self.mark_page_dirty(p1);
        }
        Ok(())
    }

    /// Writes a big-endian `u64` at byte offset `offset` and marks touched 4 KiB pages dirty.
    #[inline(always)]
    pub fn write_u64_be_at(&self, offset: usize, val: u64) -> BusResult<()> {
        let Some(s) = self.bytes.get(offset..).and_then(|tail| tail.get(..8)) else {
            return Err(BusFault::Unmapped);
        };
        let [b0, b1, b2, b3, b4, b5, b6, b7] = val.to_be_bytes();
        s[0].store(b0, Ordering::Relaxed);
        s[1].store(b1, Ordering::Relaxed);
        s[2].store(b2, Ordering::Relaxed);
        s[3].store(b3, Ordering::Relaxed);
        s[4].store(b4, Ordering::Relaxed);
        s[5].store(b5, Ordering::Relaxed);
        s[6].store(b6, Ordering::Relaxed);
        s[7].store(b7, Ordering::Relaxed);
        let p0 = offset >> 12;
        self.mark_page_dirty(p0);
        let p1 = (offset + 7) >> 12;
        if p1 != p0 {
            self.mark_page_dirty(p1);
        }
        Ok(())
    }

    /// Reads a big-endian scalar of width `size` at byte offset `offset`.
    #[inline]
    pub fn read_be(&self, offset: usize, size: AccessSize) -> BusResult<u64> {
        match size {
            AccessSize::U8 => self.read_u8_at(offset).map(u64::from),
            AccessSize::U16 => self.read_u16_be_at(offset).map(u64::from),
            AccessSize::U32 => self.read_u32_be_at(offset).map(u64::from),
            AccessSize::U64 => self.read_u64_be_at(offset),
        }
    }

    /// Writes a big-endian scalar of width `size` at byte offset `offset`, marking touched pages dirty.
    #[inline]
    pub fn write_be(&self, offset: usize, size: AccessSize, val: u64) -> BusResult<()> {
        match size {
            AccessSize::U8 => self.write_u8_at(offset, val as u8),
            AccessSize::U16 => self.write_u16_be_at(offset, val as u16),
            AccessSize::U32 => self.write_u32_be_at(offset, val as u32),
            AccessSize::U64 => self.write_u64_be_at(offset, val),
        }
    }

    /// Zeroes all bytes in RAM and marks all pages dirty.
    pub fn clear_zero(&self) {
        for cell in &self.bytes {
            cell.store(0, Ordering::Relaxed);
        }
        if !self.bytes.is_empty() {
            self.mark_range_dirty(0, self.bytes.len());
        }
    }

    pub fn is_page_dirty(&self, page_index: usize) -> bool {
        if page_index >= self.page_count {
            return false;
        }
        let word = page_index / 64;
        let bit = page_index % 64;
        (self.dirty_words[word].load(Ordering::Relaxed) & (1u64 << bit)) != 0
    }

    #[inline(always)]
    pub fn mark_page_dirty(&self, page_index: usize) {
        if page_index < self.page_count {
            let word = page_index >> 6;
            let mask = 1u64 << (page_index & 63);
            if (self.dirty_words[word].load(Ordering::Relaxed) & mask) == 0 {
                self.dirty_words[word].fetch_or(mask, Ordering::Relaxed);
            }
        }
    }

    pub fn clear_dirty(&self) {
        for w in &self.dirty_words {
            w.store(0, Ordering::Relaxed);
        }
    }

    /// Atomically drains and returns all dirty 4 KiB page indices in ascending order.
    pub fn take_dirty_pages(&self) -> Vec<usize> {
        let mut out = Vec::new();
        for (word_idx, atom) in self.dirty_words.iter().enumerate() {
            let mut bits = atom.swap(0, Ordering::Relaxed);
            while bits != 0 {
                let tz = bits.trailing_zeros() as usize;
                let page = word_idx * 64 + tz;
                if page < self.page_count {
                    out.push(page);
                }
                bits &= bits - 1;
            }
        }
        out
    }

    /// Restores RAM contents through a shared `&self` reference so boards holding `Arc<GuestMemory>`
    /// across `AddressSpace` and DMA devices can load snapshots without unique ownership.
    pub fn load_state_shared(
        &self,
        version: u32,
        reader: &mut dyn SnapshotReader,
    ) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        let raw = reader.read_bytes()?;
        if raw.len() != self.bytes.len() {
            return Err(SnapshotError::CorruptData("guest memory size mismatch"));
        }
        let _ = self.write_slice(0, &raw);
        Ok(())
    }

    fn checked_subslice(&self, offset: usize, len: usize) -> BusResult<&[AtomicU8]> {
        let end = offset.checked_add(len).ok_or(BusFault::Unmapped)?;
        self.bytes.get(offset..end).ok_or(BusFault::Unmapped)
    }

    fn mark_range_dirty(&self, offset: usize, len: usize) {
        let first_page = offset / DIRTY_PAGE_SIZE;
        let last_page = (offset + len - 1) / DIRTY_PAGE_SIZE;
        for page in first_page..=last_page {
            self.mark_page_dirty(page);
        }
    }

    fn mark_dma_range_dirty(&self, offset: usize, len: usize) {
        if len == 0 {
            return;
        }
        let first_page = offset / DIRTY_PAGE_SIZE;
        let last_page = (offset + len - 1) / DIRTY_PAGE_SIZE;
        for page in first_page..=last_page {
            if page < self.page_count {
                let word = page >> 6;
                let mask = 1u64 << (page & 63);
                if (self.dma_dirty_words[word].load(Ordering::Relaxed) & mask) == 0 {
                    self.dma_dirty_words[word].fetch_or(mask, Ordering::Relaxed);
                }
            }
        }
        self.dma_dirty_any.store(true, Ordering::Release);
    }
}

impl DmaBus for GuestMemory {
    fn read_bytes(&self, addr: PhysAddr, dst: &mut [u8]) -> BusResult<()> {
        let offset = usize::try_from(addr.raw()).map_err(|_| BusFault::Unmapped)?;
        self.read_slice(offset, dst)
    }

    fn write_bytes(&self, addr: PhysAddr, src: &[u8]) -> BusResult<()> {
        let offset = usize::try_from(addr.raw()).map_err(|_| BusFault::Unmapped)?;
        self.write_slice(offset, src)?;
        self.mark_dma_range_dirty(offset, src.len());
        Ok(())
    }
}

impl Snapshotable for GuestMemory {
    fn snapshot_id(&self) -> &'static str {
        self.snapshot_id
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        let mut raw = vec![0u8; self.bytes.len()];
        let _ = self.read_slice(0, &mut raw);
        writer.write_bytes(&raw)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.load_state_shared(version, reader)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dma_big_and_little_endian_and_dirty_bitmap_tracking() {
        let mem = GuestMemory::new(DIRTY_PAGE_SIZE * 3);
        assert_eq!(mem.page_count(), 3);
        assert!(mem.take_dirty_pages().is_empty());

        // Write crossing page 0 -> page 1 boundary (4094..4098).
        mem.write_u32_be(PhysAddr::new(4094), 0x1122_3344).unwrap();
        assert!(mem.is_page_dirty(0));
        assert!(mem.is_page_dirty(1));
        assert!(!mem.is_page_dirty(2));

        assert_eq!(mem.read_u32_be(PhysAddr::new(4094)).unwrap(), 0x1122_3344);
        assert_eq!(mem.read_u32_le(PhysAddr::new(4094)).unwrap(), 0x4433_2211);

        assert_eq!(mem.take_dirty_pages(), vec![0, 1]);
        assert!(mem.take_dirty_pages().is_empty());

        // Out-of-bounds DMA returns BusFault::Unmapped.
        assert_eq!(
            mem.read_u32_be(PhysAddr::new((DIRTY_PAGE_SIZE * 3 - 2) as u64)),
            Err(BusFault::Unmapped)
        );
    }

    #[test]
    fn snapshot_roundtrip_and_size_mismatch_detection() {
        struct Buf {
            data: Vec<u8>,
            pos: usize,
        }
        impl SnapshotWriter for Buf {
            fn write_bool(&mut self, v: bool) -> SnapshotResult<()> {
                self.write_u8(u8::from(v))
            }
            fn write_u8(&mut self, v: u8) -> SnapshotResult<()> {
                self.data.push(v);
                Ok(())
            }
            fn write_u16(&mut self, v: u16) -> SnapshotResult<()> {
                self.data.extend_from_slice(&v.to_le_bytes());
                Ok(())
            }
            fn write_u32(&mut self, v: u32) -> SnapshotResult<()> {
                self.data.extend_from_slice(&v.to_le_bytes());
                Ok(())
            }
            fn write_u64(&mut self, v: u64) -> SnapshotResult<()> {
                self.data.extend_from_slice(&v.to_le_bytes());
                Ok(())
            }
            fn write_i64(&mut self, v: i64) -> SnapshotResult<()> {
                self.data.extend_from_slice(&v.to_le_bytes());
                Ok(())
            }
            fn write_bytes(&mut self, d: &[u8]) -> SnapshotResult<()> {
                self.write_u32(d.len() as u32)?;
                self.data.extend_from_slice(d);
                Ok(())
            }
        }
        impl SnapshotReader for Buf {
            fn read_bool(&mut self) -> SnapshotResult<bool> {
                Ok(self.read_u8()? != 0)
            }
            fn read_u8(&mut self) -> SnapshotResult<u8> {
                let mut b = [0u8; 1];
                self.read_exact(&mut b)?;
                Ok(b[0])
            }
            fn read_u16(&mut self) -> SnapshotResult<u16> {
                let mut b = [0u8; 2];
                self.read_exact(&mut b)?;
                Ok(u16::from_le_bytes(b))
            }
            fn read_u32(&mut self) -> SnapshotResult<u32> {
                let mut b = [0u8; 4];
                self.read_exact(&mut b)?;
                Ok(u32::from_le_bytes(b))
            }
            fn read_u64(&mut self) -> SnapshotResult<u64> {
                let mut b = [0u8; 8];
                self.read_exact(&mut b)?;
                Ok(u64::from_le_bytes(b))
            }
            fn read_i64(&mut self) -> SnapshotResult<i64> {
                let mut b = [0u8; 8];
                self.read_exact(&mut b)?;
                Ok(u64::from_le_bytes(b) as i64)
            }
            fn read_exact(&mut self, dst: &mut [u8]) -> SnapshotResult<()> {
                let end = self.pos + dst.len();
                let s = self
                    .data
                    .get(self.pos..end)
                    .ok_or(SnapshotError::UnexpectedEof)?;
                dst.copy_from_slice(s);
                self.pos = end;
                Ok(())
            }
            fn read_bytes(&mut self) -> SnapshotResult<Vec<u8>> {
                let len = self.read_u32()? as usize;
                let mut out = vec![0u8; len];
                self.read_exact(&mut out)?;
                Ok(out)
            }
        }

        let src = GuestMemory::new(256);
        src.write_be(16, AccessSize::U64, 0x0123_4567_89AB_CDEF)
            .unwrap();

        let mut buf = Buf {
            data: Vec::new(),
            pos: 0,
        };
        src.save_state(&mut buf).unwrap();

        let mut dst = GuestMemory::new(256);
        dst.load_state(1, &mut buf).unwrap();
        assert_eq!(
            dst.read_be(16, AccessSize::U64).unwrap(),
            0x0123_4567_89AB_CDEF
        );

        let mut wrong_size = GuestMemory::new(128);
        buf.pos = 0;
        assert_eq!(
            wrong_size.load_state(1, &mut buf),
            Err(SnapshotError::CorruptData("guest memory size mismatch"))
        );
    }
}
