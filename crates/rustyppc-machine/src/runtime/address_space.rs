//! Priority-based physical address router implementing [`MemoryBus`].
//!
//! Maps RAM windows, read-only ROM windows, and dynamic MMIO devices onto a single
//! physical address space. Higher-priority regions shadow lower-priority ones; scalar
//! accesses fully contained in the highest-priority overlapping region dispatch directly
//! on the fast path, while accesses straddling region or overlay boundaries split into
//! big-endian byte-lane transfers.

use std::sync::Arc;

use rustyppc_core::addr::{AddrRange, PhysAddr};
use rustyppc_core::bus::{BusFault, BusResult, MemoryBus, MmioDevice};
use rustyppc_core::endian::{self, AccessSize};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::runtime::memory::GuestMemory;

/// Unique handle identifying a mapped region inside an [`AddressSpace`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct RegionId(pub u32);

enum RegionTarget {
    Ram {
        mem: Arc<GuestMemory>,
        mem_offset: u64,
    },
    Rom {
        data: Arc<[u8]>,
        /// When `true`, writes raise [`BusFault::TransferError`]; when `false`, writes are ignored.
        write_fault: bool,
    },
    Mmio(Box<dyn MmioDevice>),
}

struct MappedRegion {
    id: RegionId,
    range: AddrRange,
    priority: i32,
    enabled: bool,
    target: RegionTarget,
}

impl MappedRegion {
    fn read(&mut self, offset: u64, size: AccessSize) -> BusResult<u64> {
        match &mut self.target {
            RegionTarget::Ram { mem, mem_offset } => {
                let pos = mem_offset.checked_add(offset).ok_or(BusFault::Unmapped)?;
                let pos_usize = usize::try_from(pos).map_err(|_| BusFault::Unmapped)?;
                mem.read_be(pos_usize, size)
            }
            RegionTarget::Rom { data, .. } => {
                let pos = usize::try_from(offset).map_err(|_| BusFault::Unmapped)?;
                let end = pos.checked_add(size.byte_len()).ok_or(BusFault::Unmapped)?;
                let slice = data.get(pos..end).ok_or(BusFault::Unmapped)?;
                Ok(endian::read_be(slice, size))
            }
            RegionTarget::Mmio(dev) => dev.read(offset, size),
        }
    }

    fn write(&mut self, offset: u64, size: AccessSize, value: u64) -> BusResult<()> {
        match &mut self.target {
            RegionTarget::Ram { mem, mem_offset } => {
                let pos = mem_offset.checked_add(offset).ok_or(BusFault::Unmapped)?;
                let pos_usize = usize::try_from(pos).map_err(|_| BusFault::Unmapped)?;
                mem.write_be(pos_usize, size, value)
            }
            RegionTarget::Rom { write_fault, .. } => {
                if *write_fault {
                    Err(BusFault::TransferError)
                } else {
                    Ok(())
                }
            }
            RegionTarget::Mmio(dev) => dev.write(offset, size, value),
        }
    }
}

/// Physical bus router holding priority-ordered RAM, ROM, and MMIO mappings.
pub struct AddressSpace {
    /// Kept sorted in descending `priority` order (tie-broken by ascending `id`).
    regions: Vec<MappedRegion>,
    /// Unshadowed base-zero RAM window `(limit, backing)` for direct O(1) dispatch.
    fast_ram: Option<(u64, Arc<GuestMemory>)>,
    next_id: u32,
}

impl Default for AddressSpace {
    fn default() -> Self {
        Self::new()
    }
}

impl AddressSpace {
    pub fn new() -> Self {
        Self {
            regions: Vec::new(),
            fast_ram: None,
            next_id: 1,
        }
    }

    pub fn region_count(&self) -> usize {
        self.regions.len()
    }

    pub fn map_ram(
        &mut self,
        range: AddrRange,
        priority: i32,
        mem: Arc<GuestMemory>,
        mem_offset: u64,
    ) -> RegionId {
        self.insert_region(range, priority, RegionTarget::Ram { mem, mem_offset })
    }

    /// Maps an immutable ROM image over `range`.
    ///
    /// When `write_fault` is `false`, writes silently complete; when `true`, writes return
    /// [`BusFault::TransferError`] (`TEA#`).
    pub fn map_rom(
        &mut self,
        range: AddrRange,
        priority: i32,
        data: Arc<[u8]>,
        write_fault: bool,
    ) -> RegionId {
        self.insert_region(range, priority, RegionTarget::Rom { data, write_fault })
    }

    pub fn map_mmio(
        &mut self,
        range: AddrRange,
        priority: i32,
        device: Box<dyn MmioDevice>,
    ) -> RegionId {
        self.insert_region(range, priority, RegionTarget::Mmio(device))
    }

    pub fn unmap(&mut self, id: RegionId) -> bool {
        if let Some(idx) = self.regions.iter().position(|r| r.id == id) {
            self.regions.remove(idx);
            self.rebuild_fast_ram();
            true
        } else {
            false
        }
    }

    pub fn set_enabled(&mut self, id: RegionId, enabled: bool) -> bool {
        if let Some(region) = self.regions.iter_mut().find(|r| r.id == id) {
            region.enabled = enabled;
            self.rebuild_fast_ram();
            true
        } else {
            false
        }
    }

    pub fn remap(&mut self, id: RegionId, new_range: AddrRange) -> bool {
        if let Some(region) = self.regions.iter_mut().find(|r| r.id == id) {
            region.range = new_range;
            self.rebuild_fast_ram();
            true
        } else {
            false
        }
    }

    /// Resets all mapped MMIO devices (both enabled and temporarily disabled).
    pub fn reset_devices(&mut self, hard: bool) {
        for region in &mut self.regions {
            if let RegionTarget::Mmio(dev) = &mut region.target {
                dev.reset(hard);
            }
        }
    }

    fn insert_region(&mut self, range: AddrRange, priority: i32, target: RegionTarget) -> RegionId {
        let id = RegionId(self.next_id);
        self.next_id = self.next_id.checked_add(1).expect("RegionId overflow");
        self.regions.push(MappedRegion {
            id,
            range,
            priority,
            enabled: true,
            target,
        });
        self.regions
            .sort_by(|a, b| b.priority.cmp(&a.priority).then_with(|| a.id.cmp(&b.id)));
        self.rebuild_fast_ram();
        id
    }

    /// Recomputes the unshadowed `[0, limit)` RAM window whenever region topology changes.
    fn rebuild_fast_ram(&mut self) {
        self.fast_ram = None;
        let Some((ram_idx, ram_region)) = self
            .regions
            .iter()
            .enumerate()
            .find(|(_, r)| r.enabled && r.range.contains(0))
        else {
            return;
        };
        let RegionTarget::Ram {
            ref mem,
            mem_offset: 0,
        } = ram_region.target
        else {
            return;
        };
        if ram_region.range.start() != 0 {
            return;
        }
        let mut limit = ram_region.range.size().min(mem.len() as u64);
        for higher in &self.regions[..ram_idx] {
            if higher.enabled && higher.range.start() < limit {
                limit = higher.range.start();
            }
        }
        if limit > 0 {
            self.fast_ram = Some((limit, Arc::clone(mem)));
        }
    }

    fn read_scalar(&mut self, addr: PhysAddr, size: AccessSize) -> BusResult<u64> {
        let len = size.byte_len() as u64;
        let access_range = AddrRange::new(addr.raw(), len).ok_or(BusFault::Unmapped)?;

        if let Some(idx) = self.find_first_overlapping(access_range) {
            let region = &mut self.regions[idx];
            if region.range.contains_range(access_range) {
                let offset = addr.raw() - region.range.start();
                return region.read(offset, size);
            }
        } else {
            return Err(BusFault::Unmapped);
        }

        // Cross-region or partial-overlay fallback: assemble big-endian bytes individually.
        let mut buf = [0u8; 8];
        for (i, slot) in buf[..size.byte_len()].iter_mut().enumerate() {
            let byte_addr = addr.checked_add(i as u64).ok_or(BusFault::Unmapped)?;
            *slot = self.read_byte(byte_addr)?;
        }
        Ok(endian::read_be(&buf[..size.byte_len()], size))
    }

    fn write_scalar(&mut self, addr: PhysAddr, size: AccessSize, value: u64) -> BusResult<()> {
        let len = size.byte_len() as u64;
        let access_range = AddrRange::new(addr.raw(), len).ok_or(BusFault::Unmapped)?;

        if let Some(idx) = self.find_first_overlapping(access_range) {
            let region = &mut self.regions[idx];
            if region.range.contains_range(access_range) {
                let offset = addr.raw() - region.range.start();
                return region.write(offset, size, value);
            }
        } else {
            return Err(BusFault::Unmapped);
        }

        let mut buf = [0u8; 8];
        endian::write_be(&mut buf[..size.byte_len()], size, value);
        for (i, &byte) in buf[..size.byte_len()].iter().enumerate() {
            let byte_addr = addr.checked_add(i as u64).ok_or(BusFault::Unmapped)?;
            self.write_byte(byte_addr, byte)?;
        }
        self.rebuild_fast_ram();
        Ok(())
    }

    fn read_byte(&mut self, addr: PhysAddr) -> BusResult<u8> {
        let raw = addr.raw();
        for region in &mut self.regions {
            if region.enabled && region.range.contains(raw) {
                let offset = raw - region.range.start();
                return region.read(offset, AccessSize::U8).map(|v| v as u8);
            }
        }
        Err(BusFault::Unmapped)
    }

    fn write_byte(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
        let raw = addr.raw();
        for region in &mut self.regions {
            if region.enabled && region.range.contains(raw) {
                let offset = raw - region.range.start();
                return region.write(offset, AccessSize::U8, u64::from(val));
            }
        }
        Err(BusFault::Unmapped)
    }

    fn find_first_overlapping(&self, access_range: AddrRange) -> Option<usize> {
        self.regions
            .iter()
            .position(|r| r.enabled && r.range.overlaps(access_range))
    }
}

impl MemoryBus for AddressSpace {
    #[inline]
    fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8> {
        let pa = addr.raw();
        if let Some((limit, ref mem)) = self.fast_ram
            && pa < limit
        {
            return mem.read_u8_at(pa as usize);
        }
        self.read_byte(addr)
    }

    #[inline]
    fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16> {
        let pa = addr.raw();
        if let Some((limit, ref mem)) = self.fast_ram
            && pa.checked_add(2).is_some_and(|end| end <= limit)
        {
            return mem.read_u16_be_at(pa as usize);
        }
        self.read_scalar(addr, AccessSize::U16).map(|v| v as u16)
    }

    #[inline]
    fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
        let pa = addr.raw();
        if let Some((limit, ref mem)) = self.fast_ram
            && pa.checked_add(4).is_some_and(|end| end <= limit)
        {
            return mem.read_u32_be_at(pa as usize);
        }
        self.read_scalar(addr, AccessSize::U32).map(|v| v as u32)
    }

    #[inline]
    fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64> {
        let pa = addr.raw();
        if let Some((limit, ref mem)) = self.fast_ram
            && pa.checked_add(8).is_some_and(|end| end <= limit)
        {
            return mem.read_u64_be_at(pa as usize);
        }
        self.read_scalar(addr, AccessSize::U64)
    }

    #[inline]
    fn write_u8(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
        let pa = addr.raw();
        if let Some((limit, ref mem)) = self.fast_ram
            && pa < limit
        {
            return mem.write_u8_at(pa as usize, val);
        }
        self.write_byte(addr, val)
    }

    #[inline]
    fn write_u16(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
        let pa = addr.raw();
        if let Some((limit, ref mem)) = self.fast_ram
            && pa.checked_add(2).is_some_and(|end| end <= limit)
        {
            return mem.write_u16_be_at(pa as usize, val);
        }
        self.write_scalar(addr, AccessSize::U16, u64::from(val))
    }

    #[inline]
    fn write_u32(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
        let pa = addr.raw();
        if let Some((limit, ref mem)) = self.fast_ram
            && pa.checked_add(4).is_some_and(|end| end <= limit)
        {
            return mem.write_u32_be_at(pa as usize, val);
        }
        self.write_scalar(addr, AccessSize::U32, u64::from(val))
    }

    #[inline]
    fn write_u64(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
        let pa = addr.raw();
        if let Some((limit, ref mem)) = self.fast_ram
            && pa.checked_add(8).is_some_and(|end| end <= limit)
        {
            return mem.write_u64_be_at(pa as usize, val);
        }
        self.write_scalar(addr, AccessSize::U64, val)
    }
}

impl Snapshotable for AddressSpace {
    fn snapshot_id(&self) -> &'static str {
        "machine.address_space"
    }

    /// Saves dynamic mapping flags/ranges and all mapped MMIO device states.
    ///
    /// Backing RAM (`GuestMemory`) is snapshotted separately by the owning machine so shared
    /// RAM windows are never duplicated.
    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.regions.len() as u32)?;
        for region in &self.regions {
            writer.write_u32(region.id.0)?;
            writer.write_u64(region.range.start())?;
            writer.write_u64(region.range.size())?;
            writer.write_bool(region.enabled)?;
            match &region.target {
                RegionTarget::Mmio(dev) => {
                    writer.write_bool(true)?;
                    writer.write_bytes(dev.snapshot_id().as_bytes())?;
                    writer.write_u32(dev.snapshot_version())?;
                    dev.save_state(writer)?;
                }
                RegionTarget::Ram { .. } | RegionTarget::Rom { .. } => {
                    writer.write_bool(false)?;
                }
            }
        }
        Ok(())
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        let count = reader.read_u32()? as usize;
        if count != self.regions.len() {
            return Err(SnapshotError::CorruptData(
                "address space region count mismatch",
            ));
        }
        for region in &mut self.regions {
            let saved_id = reader.read_u32()?;
            if saved_id != region.id.0 {
                return Err(SnapshotError::CorruptData(
                    "address space region id mismatch",
                ));
            }
            let start = reader.read_u64()?;
            let size = reader.read_u64()?;
            region.range = AddrRange::new(start, size)
                .ok_or(SnapshotError::CorruptData("invalid region range"))?;
            region.enabled = reader.read_bool()?;
            let has_mmio = reader.read_bool()?;
            match (&mut region.target, has_mmio) {
                (RegionTarget::Mmio(dev), true) => {
                    let id_bytes = reader.read_bytes()?;
                    if id_bytes != dev.snapshot_id().as_bytes() {
                        return Err(SnapshotError::CorruptData("mmio device id mismatch"));
                    }
                    let dev_ver = reader.read_u32()?;
                    dev.load_state(dev_ver, reader)?;
                }
                (RegionTarget::Ram { .. } | RegionTarget::Rom { .. }, false) => {}
                _ => {
                    return Err(SnapshotError::CorruptData(
                        "address space region kind mismatch",
                    ));
                }
            }
        }
        self.rebuild_fast_ram();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct RegDevice {
        bytes: [u8; 4],
        resets: u32,
    }

    impl Snapshotable for RegDevice {
        fn snapshot_id(&self) -> &'static str {
            "test.reg_dev"
        }

        fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
            writer.write_bytes(&self.bytes)?;
            writer.write_u32(self.resets)
        }

        fn load_state(
            &mut self,
            _version: u32,
            reader: &mut dyn SnapshotReader,
        ) -> SnapshotResult<()> {
            let b = reader.read_bytes()?;
            self.bytes.copy_from_slice(&b);
            self.resets = reader.read_u32()?;
            Ok(())
        }
    }

    impl MmioDevice for RegDevice {
        fn read(&mut self, offset: u64, size: AccessSize) -> BusResult<u64> {
            let idx = offset as usize;
            let end = idx + size.byte_len();
            let s = self.bytes.get(idx..end).ok_or(BusFault::Unmapped)?;
            Ok(endian::read_be(s, size))
        }

        fn write(&mut self, offset: u64, size: AccessSize, value: u64) -> BusResult<()> {
            let idx = offset as usize;
            let end = idx + size.byte_len();
            let s = self.bytes.get_mut(idx..end).ok_or(BusFault::Unmapped)?;
            endian::write_be(s, size, value);
            Ok(())
        }

        fn reset(&mut self, _hard: bool) {
            self.bytes = [0; 4];
            self.resets += 1;
        }
    }

    #[test]
    fn priority_overlay_cross_boundary_split_and_dynamic_remap() {
        let mut bus = AddressSpace::new();
        let ram = Arc::new(GuestMemory::new(0x1000));
        ram.write_be(0x10, AccessSize::U32, 0x1122_3344).unwrap();

        let _ram_id = bus.map_ram(AddrRange::new(0x0000, 0x1000).unwrap(), 0, ram, 0);

        // Higher-priority 2-byte MMIO overlay covering 0x12..0x14 (last two bytes of 0x10..0x14).
        let dev = Box::new(RegDevice {
            bytes: [0xAA, 0xBB, 0xCC, 0xDD],
            resets: 0,
        });
        let ov_id = bus.map_mmio(AddrRange::new(0x12, 2).unwrap(), 10, dev);

        // 4-byte read at 0x10 straddles RAM (0x10..0x12 = 0x11, 0x22) and overlay (0x12..0x14 = 0xAA, 0xBB).
        assert_eq!(bus.read_u32(PhysAddr::new(0x10)).unwrap(), 0x1122_AABB);

        // 4-byte write at 0x10 routes first 2 bytes to RAM and last 2 bytes to overlay.
        bus.write_u32(PhysAddr::new(0x10), 0x5566_7788).unwrap();
        assert_eq!(bus.read_u16(PhysAddr::new(0x10)).unwrap(), 0x5566);
        assert_eq!(bus.read_u16(PhysAddr::new(0x12)).unwrap(), 0x7788);

        // Disabling overlay exposes original underlying RAM bytes (0x33, 0x44).
        assert!(bus.set_enabled(ov_id, false));
        assert_eq!(bus.read_u32(PhysAddr::new(0x10)).unwrap(), 0x5566_3344);

        // Remapping and re-enabling moves the MMIO device cleanly.
        assert!(bus.remap(ov_id, AddrRange::new(0x2000, 4).unwrap()));
        assert!(bus.set_enabled(ov_id, true));
        assert_eq!(bus.read_u32(PhysAddr::new(0x2000)).unwrap(), 0x7788_CCDD);

        // Reset clears MMIO device registers.
        bus.reset_devices(true);
        assert_eq!(bus.read_u32(PhysAddr::new(0x2000)).unwrap(), 0);
    }

    #[test]
    fn rom_write_policy_and_unmapped_fault() {
        let mut bus = AddressSpace::new();
        let rom_bytes: Arc<[u8]> = Arc::from([0xDE, 0xAD, 0xBE, 0xEF]);

        let _silent = bus.map_rom(
            AddrRange::new(0xFFF0_0000, 4).unwrap(),
            0,
            Arc::clone(&rom_bytes),
            false,
        );
        let _strict = bus.map_rom(AddrRange::new(0xFFF8_0000, 4).unwrap(), 0, rom_bytes, true);

        assert_eq!(
            bus.read_u32(PhysAddr::new(0xFFF0_0000)).unwrap(),
            0xDEAD_BEEF
        );
        // Silent ROM ignores writes without altering data.
        bus.write_u32(PhysAddr::new(0xFFF0_0000), 0x1234_5678)
            .unwrap();
        assert_eq!(
            bus.read_u32(PhysAddr::new(0xFFF0_0000)).unwrap(),
            0xDEAD_BEEF
        );

        // Strict ROM raises TransferError (TEA#).
        assert_eq!(
            bus.write_u32(PhysAddr::new(0xFFF8_0000), 0x1234_5678),
            Err(BusFault::TransferError)
        );
        // Unmapped address returns BusFault::Unmapped.
        assert_eq!(
            bus.read_u32(PhysAddr::new(0x5000_0000)),
            Err(BusFault::Unmapped)
        );
    }
}
