//! Physical bus, MMIO device, and DMA memory contracts.

use core::fmt;
use std::error::Error;

use crate::addr::PhysAddr;
use crate::endian::AccessSize;
use crate::snapshot::Snapshotable;

/// Synchronous physical-bus termination fault.
///
/// Alignment exceptions (`0x00600`) and MMU write-protection faults (DSI `0x00300`)
/// are raised by the CPU/MMU before a physical bus cycle begins; asynchronous `MCP#`
/// assertions travel over the interrupt/signal path rather than bus return values
/// (`MPC750UM §4.5.2`, `MPC106UM §9`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum BusFault {
    /// No target claimed the physical address (e.g. unpopulated space or PCI Master Abort).
    ///
    /// A host bridge typically converts this into bus float (`0xFF..FF`) or
    /// [`Self::TransferError`] depending on its error-enable configuration (`MPC106UM Table 3-4`).
    Unmapped,
    /// Target or bridge terminated the transfer with `TEA#` (Transfer Error Acknowledge),
    /// triggering a synchronous Machine Check (`0x00200`) or checkstop on the CPU.
    TransferError,
}

impl fmt::Display for BusFault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unmapped => f.write_str("unmapped physical address"),
            Self::TransferError => f.write_str("bus transfer error (TEA)"),
        }
    }
}

impl Error for BusFault {}

pub type BusResult<T> = Result<T, BusFault>;

/// CPU-facing physical memory bus.
///
/// Scalar reads and writes operate in the 60x processor's big-endian byte view,
/// returning and accepting host-native integer values.
pub trait MemoryBus {
    fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8>;
    fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16>;
    fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32>;
    fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64>;

    fn write_u8(&mut self, addr: PhysAddr, val: u8) -> BusResult<()>;
    fn write_u16(&mut self, addr: PhysAddr, val: u16) -> BusResult<()>;
    fn write_u32(&mut self, addr: PhysAddr, val: u32) -> BusResult<()>;
    fn write_u64(&mut self, addr: PhysAddr, val: u64) -> BusResult<()>;
}

/// Memory-mapped hardware device endpoint.
///
/// `offset` is relative to the start of the mapped MMIO window. Read results occupy
/// the low `size` bytes of the returned `u64`; write inputs supply data in the low
/// `size` bytes of `value`.
pub trait MmioDevice: Snapshotable + Send {
    fn read(&mut self, offset: u64, size: AccessSize) -> BusResult<u64>;
    fn write(&mut self, offset: u64, size: AccessSize, value: u64) -> BusResult<()>;

    /// Resets device state for a hard (power-on) or soft system reset.
    fn reset(&mut self, _hard: bool) {}
}

/// Shared physical-memory view for DMA engines and bus-mastering peripherals.
///
/// Methods take `&self` (`Send + Sync`) so multiple DMA masters can hold shared
/// handles to backing memory without locks or interior borrow conflicts.
pub trait DmaBus: Send + Sync {
    fn read_bytes(&self, addr: PhysAddr, dst: &mut [u8]) -> BusResult<()>;
    fn write_bytes(&self, addr: PhysAddr, src: &[u8]) -> BusResult<()>;

    fn read_u32_be(&self, addr: PhysAddr) -> BusResult<u32> {
        let mut buf = [0u8; 4];
        self.read_bytes(addr, &mut buf)?;
        Ok(u32::from_be_bytes(buf))
    }

    fn read_u32_le(&self, addr: PhysAddr) -> BusResult<u32> {
        let mut buf = [0u8; 4];
        self.read_bytes(addr, &mut buf)?;
        Ok(u32::from_le_bytes(buf))
    }

    fn write_u32_be(&self, addr: PhysAddr, val: u32) -> BusResult<()> {
        self.write_bytes(addr, &val.to_be_bytes())
    }

    fn write_u32_le(&self, addr: PhysAddr, val: u32) -> BusResult<()> {
        self.write_bytes(addr, &val.to_le_bytes())
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use super::*;
    use crate::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter};

    struct TestRam(Mutex<Vec<u8>>);

    impl DmaBus for TestRam {
        fn read_bytes(&self, addr: PhysAddr, dst: &mut [u8]) -> BusResult<()> {
            let mem = self.0.lock().unwrap();
            let start = usize::try_from(addr.raw()).map_err(|_| BusFault::Unmapped)?;
            let end = start.checked_add(dst.len()).ok_or(BusFault::Unmapped)?;
            let slice = mem.get(start..end).ok_or(BusFault::Unmapped)?;
            dst.copy_from_slice(slice);
            Ok(())
        }

        fn write_bytes(&self, addr: PhysAddr, src: &[u8]) -> BusResult<()> {
            let mut mem = self.0.lock().unwrap();
            let start = usize::try_from(addr.raw()).map_err(|_| BusFault::Unmapped)?;
            let end = start.checked_add(src.len()).ok_or(BusFault::Unmapped)?;
            let slice = mem.get_mut(start..end).ok_or(BusFault::Unmapped)?;
            slice.copy_from_slice(src);
            Ok(())
        }
    }

    struct DummyMmio;

    impl Snapshotable for DummyMmio {
        fn snapshot_id(&self) -> &'static str {
            "test.dummy"
        }

        fn save_state(&self, _writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
            Ok(())
        }

        fn load_state(
            &mut self,
            _version: u32,
            _reader: &mut dyn SnapshotReader,
        ) -> SnapshotResult<()> {
            Ok(())
        }
    }

    impl MmioDevice for DummyMmio {
        fn read(&mut self, _offset: u64, _size: AccessSize) -> BusResult<u64> {
            Ok(0)
        }

        fn write(&mut self, _offset: u64, _size: AccessSize, _value: u64) -> BusResult<()> {
            Ok(())
        }
    }

    #[test]
    fn bus_fault_is_compact() {
        assert_eq!(core::mem::size_of::<BusFault>(), 1);
        assert!(core::mem::size_of::<BusResult<u64>>() <= 16);
    }

    #[test]
    fn dma_bus_default_word_helpers() {
        let ram = TestRam(Mutex::new(vec![0u8; 16]));
        ram.write_u32_be(PhysAddr::new(0), 0x1234_5678).unwrap();
        assert_eq!(ram.read_u32_be(PhysAddr::new(0)), Ok(0x1234_5678));
        assert_eq!(ram.read_u32_le(PhysAddr::new(0)), Ok(0x7856_3412));

        ram.write_u32_le(PhysAddr::new(4), 0xAABB_CCDD).unwrap();
        assert_eq!(ram.read_u32_le(PhysAddr::new(4)), Ok(0xAABB_CCDD));
        assert_eq!(ram.read_u32_be(PhysAddr::new(16)), Err(BusFault::Unmapped));
    }

    #[test]
    fn mmio_and_dma_traits_are_object_safe() {
        let mut dev: Box<dyn MmioDevice> = Box::new(DummyMmio);
        dev.reset(true);
        assert_eq!(dev.read(0, AccessSize::U32), Ok(0));

        let ram: Box<dyn DmaBus> = Box::new(TestRam(Mutex::new(vec![0u8; 4])));
        assert_eq!(ram.read_u32_be(PhysAddr::new(0)), Ok(0));
    }
}
