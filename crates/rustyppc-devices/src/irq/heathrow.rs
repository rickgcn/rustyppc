//! Apple Heathrow 64-bit Interrupt Controller (`G3DEVNOTE §2`).
//!
//! Exposed at Heathrow `BAR0` offsets `0x00010..=0x0002F` as two 32-bit little-endian banks:
//! - High bank (`IRQ 32..=63`): `0x10` `EVENTS` (RO), `0x14` `MASK` (RW), `0x18` `CLEAR` (WO/W1C),
//!   `0x1C` `LEVELS` (RO)
//! - Low bank (`IRQ 0..=31`): `0x20` `EVENTS` (RO), `0x24` `MASK` (RW), `0x28` `CLEAR` (WO/W1C),
//!   `0x2C` `LEVELS` (RO)
//!
//! All register state uses `AtomicU32` cells so the same `Arc<HeathrowIrq>` serves as a
//! lock-free [`IrqSink`] for peripherals, an [`InterruptController`] for the CPU core,
//! and the MMIO register block inside Heathrow.
//!
//! # Unimplemented Hardware Scope
//!
//! - **Sub-word MMIO transfers**: [`HeathrowIrq::read_reg`] and [`HeathrowIrq::write_reg`] accept
//!   only 32-bit aligned accesses (`AccessSize::U32`) and return [`BusFault::TransferError`] for
//!   `U8`/`U16`/`U64` sizes instead of partial-word byte-lane masking.
//! - **Physical pin polarity and `NMI` / `MCP#` input**: Callers drive logical asserted state
//!   through [`IrqSink`] rather than active-low board wiring; the dedicated programmer's-switch
//!   `NMI` input and multi-CPU routing are not modeled (pending interrupts target [`CpuId`] `0`).
//! - **Non-interrupt Heathrow register blocks**: Only the `0x00010..=0x0002F` interrupt window is
//!   implemented here; `FCR` (`0x34..=0x3F`), `DBDMA` channels, `ESCC`, `VIA`, and `NVRAM` are
//!   owned by sibling modules and the enclosing Heathrow ASIC.

use std::fmt;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};

use rustyppc_core::bus::{BusFault, BusResult};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{CpuId, InterruptController, IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{TraceKind, TraceLevel, TraceSink, TraceSubsystem};

/// Standard Heathrow IRQ line assignments on Gossamer (`G3DEVNOTE`, Apple Heathrow).
pub mod line {
    use rustyppc_core::irq::IrqId;

    pub const MESH_SCSI: IrqId = IrqId(12);
    pub const IDE0: IrqId = IrqId(13);
    pub const IDE1: IrqId = IrqId(14);
    pub const SCC_A: IrqId = IrqId(15);
    pub const SCC_B: IrqId = IrqId(16);
    pub const AUDIO: IrqId = IrqId(17);
    pub const VIA_CUDA: IrqId = IrqId(18);
    pub const SWIM3: IrqId = IrqId(19);
    pub const ATI_VIDEO: IrqId = IrqId(22);
    pub const PCI_SLOT_A: IrqId = IrqId(23);
    pub const PCI_SLOT_B: IrqId = IrqId(24);
    pub const PCI_SLOT_C: IrqId = IrqId(25);
    pub const BMAC_TX_DMA: IrqId = IrqId(32);
    pub const BMAC_RX_DMA: IrqId = IrqId(33);
    pub const BMAC: IrqId = IrqId(42);
}

/// Default level-triggered bitmasks for Apple Heathrow (`IRQ 20..=28` in low bank, none in high bank).
///
/// Matches Apple Heathrow silicon and `OpenDarwin`'s `AppleHeathrow` interrupt controller:
/// - External/PCI/video/media-bay lines `20..=28` (`0x1FF0_0000`) are level-sensitive and remain
///   latched in `EVENTS` on per-bit `CLEAR` while their input wire stays asserted.
/// - Internal `DBDMA` channels (`0..=11` and `32..=33`) are edge pulses that latch both `EVENTS`
///   and `LEVELS` until cleared per-bit.
/// - Onboard device lines (`12..=19`, `29..=31`, `34..=63`, such as `MESH`, `IDE0/1`, `SCC`,
///   `AUDIO`, `VIA/Cuda`, `SWIM3`, and `BMAC`) reflect live wire state in `LEVELS` while latching
///   rising `0 -> 1` edges in `EVENTS` until cleared via `CLEAR` (allowing deferred interrupt
///   handlers to return before servicing the device).
pub const DEFAULT_LEVEL_MASK_LOW: u32 = 0x1FF0_0000;
pub const DEFAULT_LEVEL_MASK_HIGH: u32 = 0x0000_0000;

/// Default `DBDMA` pulse-latch bitmasks (`IRQ 0..=11` in low bank, `IRQ 32..=33` in high bank)
/// whose pulses latch into both `EVENTS` and `LEVELS` until cleared per-bit.
const DEFAULT_PULSE_LEVEL_MASK_LOW: u32 = 0x0000_0FFF;
const DEFAULT_PULSE_LEVEL_MASK_HIGH: u32 = 0x0000_0003;

#[derive(Debug)]
struct IrqBank {
    events: AtomicU32,
    mask: AtomicU32,
    levels: AtomicU32,
    level_mask: u32,
    pulse_level_mask: u32,
}

impl IrqBank {
    const fn new(level_mask: u32, pulse_level_mask: u32) -> Self {
        Self {
            events: AtomicU32::new(0),
            mask: AtomicU32::new(0),
            levels: AtomicU32::new(0),
            level_mask,
            pulse_level_mask,
        }
    }

    fn set_level(&self, bit: u32, high: bool) {
        if high {
            let prev = self.levels.fetch_or(bit, Ordering::AcqRel);
            if (prev & bit) == 0 {
                self.events.fetch_or(bit, Ordering::AcqRel);
            }
        } else {
            self.levels.fetch_and(!bit, Ordering::AcqRel);
            if (self.level_mask & bit) != 0 {
                self.events.fetch_and(!bit, Ordering::AcqRel);
            }
        }
    }

    fn pulse(&self, bit: u32) {
        // On Apple Heathrow, edge/DBDMA interrupt latches (IRQ 0..=11, 32..=33) are visible in both
        // `EVENTS` and `LEVELS` until explicitly acknowledged via a per-bit `CLEAR` write;
        // Classic Mac OS's `heathrow-ata` driver polls `LOW_LEVELS` for DBDMA completion.
        if (self.pulse_level_mask & bit) != 0 {
            self.levels.fetch_or(bit, Ordering::AcqRel);
        }
        self.events.fetch_or(bit, Ordering::AcqRel);
    }

    fn write_mask(&self, val: u32) -> u32 {
        let prev = self.mask.swap(val, Ordering::AcqRel);
        let newly_enabled_levels =
            (val & !prev) & self.level_mask & self.levels.load(Ordering::Acquire);
        if newly_enabled_levels != 0 {
            self.events.fetch_or(newly_enabled_levels, Ordering::AcqRel);
        }
        prev
    }

    fn masked_events(&self) -> u32 {
        self.events.load(Ordering::Acquire) & self.mask.load(Ordering::Acquire)
    }

    fn clear_events(&self, w1c: u32) {
        // Bit 31 (`0x8000_0000`) is Heathrow's master interrupt clear (`INT_MCLR`): it clears
        // all latched event bits without clearing `LEVELS` or re-latching still-asserted lines,
        // deasserting CPU `INT#` while preserving `LEVELS` for driver handlers.
        if (w1c & 0x8000_0000) != 0 {
            self.events.store(0, Ordering::Release);
            return;
        }
        let pulse_clear = w1c & self.pulse_level_mask;
        if pulse_clear != 0 {
            self.levels.fetch_and(!pulse_clear, Ordering::AcqRel);
        }
        let levels = self.levels.load(Ordering::Acquire) & self.level_mask;
        let _ = self
            .events
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |cur| {
                Some((cur & !w1c) | levels)
            });
    }

    fn has_pending(&self) -> bool {
        let ev = self.events.load(Ordering::Acquire);
        let mk = self.mask.load(Ordering::Acquire);
        (ev & mk) != 0
    }

    fn highest_pending_bit(&self) -> Option<u16> {
        let active = self.events.load(Ordering::Acquire) & self.mask.load(Ordering::Acquire);
        if active == 0 {
            None
        } else {
            Some(active.trailing_zeros() as u16)
        }
    }

    fn reset(&self) {
        self.events.store(0, Ordering::Release);
        self.mask.store(0, Ordering::Release);
        self.levels.store(0, Ordering::Release);
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.events.load(Ordering::Acquire))?;
        writer.write_u32(self.mask.load(Ordering::Acquire))?;
        writer.write_u32(self.levels.load(Ordering::Acquire))
    }

    fn load_state(&self, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.events.store(reader.read_u32()?, Ordering::Release);
        self.mask.store(reader.read_u32()?, Ordering::Release);
        self.levels.store(reader.read_u32()?, Ordering::Release);
        Ok(())
    }
}

/// Lock-free 64-line Apple Heathrow interrupt controller.
pub struct HeathrowIrq {
    low: IrqBank,
    high: IrqBank,
    any_pending: AtomicBool,
    clock_ns: AtomicU64,
    trace: OnceLock<Arc<dyn TraceSink>>,
}

impl fmt::Debug for HeathrowIrq {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("HeathrowIrq")
            .field("low", &self.low)
            .field("high", &self.high)
            .finish()
    }
}

impl Default for HeathrowIrq {
    fn default() -> Self {
        Self::new()
    }
}

impl HeathrowIrq {
    pub const fn new() -> Self {
        Self::with_level_masks(DEFAULT_LEVEL_MASK_LOW, DEFAULT_LEVEL_MASK_HIGH)
    }

    pub const fn with_level_masks(level_mask_low: u32, level_mask_high: u32) -> Self {
        Self {
            low: IrqBank::new(
                level_mask_low,
                DEFAULT_PULSE_LEVEL_MASK_LOW & !level_mask_low,
            ),
            high: IrqBank::new(
                level_mask_high,
                DEFAULT_PULSE_LEVEL_MASK_HIGH & !level_mask_high,
            ),
            any_pending: AtomicBool::new(false),
            clock_ns: AtomicU64::new(0),
            trace: OnceLock::new(),
        }
    }

    #[inline]
    fn refresh_pending(&self) {
        let pending = self.low.has_pending() || self.high.has_pending();
        self.any_pending.store(pending, Ordering::Release);
    }

    pub fn attach_trace(&self, trace: Arc<dyn TraceSink>) {
        let _ = self.trace.set(trace);
    }

    pub fn set_now(&self, now: VirtTime) {
        self.clock_ns.store(now.as_nanos(), Ordering::Relaxed);
    }

    fn now(&self) -> VirtTime {
        VirtTime::from_nanos(self.clock_ns.load(Ordering::Relaxed))
    }

    /// Reads a Heathrow interrupt register at BAR0 offset `0x10..=0x2F` (little-endian PCI value).
    pub fn read_reg(&self, offset: u64, size: AccessSize) -> BusResult<u64> {
        if size != AccessSize::U32 {
            return Err(BusFault::TransferError);
        }
        let val = match offset {
            0x10 => self.high.masked_events(),
            0x14 => self.high.mask.load(Ordering::Acquire),
            0x18 => 0,
            0x1C => self.high.levels.load(Ordering::Acquire),
            0x20 => self.low.masked_events(),
            0x24 => self.low.mask.load(Ordering::Acquire),
            0x28 => 0,
            0x2C => self.low.levels.load(Ordering::Acquire),
            _ => return Err(BusFault::Unmapped),
        };
        Ok(u64::from(val))
    }

    /// Writes a Heathrow interrupt register at BAR0 offset `0x10..=0x2F` (little-endian PCI value).
    pub fn write_reg(&self, offset: u64, size: AccessSize, value: u64) -> BusResult<()> {
        if size != AccessSize::U32 {
            return Err(BusFault::TransferError);
        }
        let val = value as u32;
        match offset {
            0x10 | 0x1C | 0x20 | 0x2C => Ok(()), // Events and Levels are read-only.
            0x14 => {
                let prev = self.high.write_mask(val);
                self.refresh_pending();
                if prev != val
                    && let Some(trace) = self.trace.get()
                    && trace.is_enabled(TraceSubsystem::IRQ, TraceLevel::Debug)
                {
                    trace.record(
                        self.now(),
                        None,
                        TraceSubsystem::IRQ,
                        TraceLevel::Debug,
                        TraceKind::Text(format!("high mask {prev:#010X} -> {val:#010X}")),
                    );
                }
                Ok(())
            }
            0x18 => {
                self.high.clear_events(val);
                self.refresh_pending();
                Ok(())
            }
            0x24 => {
                let prev = self.low.write_mask(val);
                self.refresh_pending();
                if prev != val
                    && let Some(trace) = self.trace.get()
                    && trace.is_enabled(TraceSubsystem::IRQ, TraceLevel::Debug)
                {
                    trace.record(
                        self.now(),
                        None,
                        TraceSubsystem::IRQ,
                        TraceLevel::Debug,
                        TraceKind::Text(format!("low mask {prev:#010X} -> {val:#010X}")),
                    );
                }
                Ok(())
            }
            0x28 => {
                self.low.clear_events(val);
                self.refresh_pending();
                Ok(())
            }
            _ => Err(BusFault::Unmapped),
        }
    }

    /// Restores state through a shared `&self` reference so boards sharing `Arc<HeathrowIrq>`
    /// across peripherals and CPU dispatch can load snapshots without unique ownership.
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
        self.low.load_state(reader)?;
        self.high.load_state(reader)?;
        self.refresh_pending();
        Ok(())
    }

    pub fn reset_shared(&self) {
        self.low.reset();
        self.high.reset();
        self.any_pending.store(false, Ordering::Release);
    }
}

impl IrqSink for HeathrowIrq {
    fn set_level(&self, irq: IrqId, high: bool) {
        if irq.0 < 32 {
            self.low.set_level(1u32 << irq.0, high);
        } else if irq.0 < 64 {
            self.high.set_level(1u32 << (irq.0 - 32), high);
        }
        self.refresh_pending();
        if let Some(trace) = self.trace.get()
            && trace.is_enabled(TraceSubsystem::IRQ, TraceLevel::Trace)
        {
            trace.record(
                self.now(),
                None,
                TraceSubsystem::IRQ,
                TraceLevel::Trace,
                TraceKind::Irq { irq, high },
            );
        }
    }

    fn pulse(&self, irq: IrqId) {
        if irq.0 < 32 {
            self.low.pulse(1u32 << irq.0);
        } else if irq.0 < 64 {
            self.high.pulse(1u32 << (irq.0 - 32));
        }
        self.refresh_pending();
        if let Some(trace) = self.trace.get()
            && trace.is_enabled(TraceSubsystem::IRQ, TraceLevel::Trace)
        {
            trace.record(
                self.now(),
                None,
                TraceSubsystem::IRQ,
                TraceLevel::Trace,
                TraceKind::Irq { irq, high: true },
            );
        }
    }
}

impl Snapshotable for HeathrowIrq {
    fn snapshot_id(&self) -> &'static str {
        "irq.heathrow"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        self.low.save_state(writer)?;
        self.high.save_state(writer)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.load_state_shared(version, reader)
    }
}

impl InterruptController for HeathrowIrq {
    #[inline]
    fn is_pending_for(&self, cpu: CpuId) -> bool {
        cpu == CpuId(0) && self.any_pending.load(Ordering::Acquire)
    }

    fn acknowledge(&mut self, cpu: CpuId) -> Option<IrqId> {
        if cpu != CpuId(0) {
            return None;
        }
        if let Some(bit) = self.low.highest_pending_bit() {
            Some(IrqId(bit))
        } else {
            self.high.highest_pending_bit().map(|b| IrqId(32 + b))
        }
    }

    fn reset(&mut self, _hard: bool) {
        self.reset_shared();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn level_and_edge_irqs_mask_and_w1c_clear_behave_accurately() {
        let mut pic = HeathrowIrq::new();

        // Raise level-triggered ATI_VIDEO (IRQ 22, in 0x1FF0_0000) while masked:
        // LEVELS shows the live wire, while masked EVENTS and CPU INT# remain 0.
        pic.raise(line::ATI_VIDEO);
        assert!(!pic.is_pending_for(CpuId(0)));
        assert_eq!(pic.read_reg(0x20, AccessSize::U32).unwrap(), 0);
        assert_eq!(pic.read_reg(0x2C, AccessSize::U32).unwrap(), 1 << 22);

        // Enable IRQ 22 in low mask (0x24) -> EVENTS exposes it and CPU INT# asserts.
        pic.write_reg(0x24, AccessSize::U32, 1 << 22).unwrap();
        assert_eq!(pic.read_reg(0x20, AccessSize::U32).unwrap(), 1 << 22);
        assert!(pic.is_pending_for(CpuId(0)));
        assert!(!pic.is_pending_for(CpuId(1)));
        assert_eq!(pic.acknowledge(CpuId(0)), Some(line::ATI_VIDEO));

        // Writing per-bit CLEAR while level line (20..=28) is still high keeps event asserted.
        pic.write_reg(0x28, AccessSize::U32, 1 << 22).unwrap();
        assert!(pic.is_pending_for(CpuId(0)));

        // Masking IRQ 22 deasserts CPU INT# and hides it from EVENTS; re-enabling while
        // the wire is still asserted re-latches EVENTS immediately.
        pic.write_reg(0x24, AccessSize::U32, 0).unwrap();
        assert!(!pic.is_pending_for(CpuId(0)));
        assert_eq!(pic.read_reg(0x20, AccessSize::U32).unwrap(), 0);
        pic.write_reg(0x24, AccessSize::U32, 1 << 22).unwrap();
        assert!(pic.is_pending_for(CpuId(0)));

        // Lowering level line deasserts IRQ 22 cleanly.
        pic.lower(line::ATI_VIDEO);
        assert!(!pic.is_pending_for(CpuId(0)));
        assert_eq!(pic.read_reg(0x2C, AccessSize::U32).unwrap(), 0);

        // Pulse edge-triggered DBDMA IRQ 2 -> latches both EVENTS and LEVELS until CLEAR.
        pic.pulse(IrqId(2));
        pic.write_reg(0x24, AccessSize::U32, 1 << 2).unwrap();
        assert!(pic.is_pending_for(CpuId(0)));
        assert_eq!(pic.read_reg(0x20, AccessSize::U32).unwrap(), 1 << 2);
        assert_eq!(pic.read_reg(0x2C, AccessSize::U32).unwrap(), 1 << 2);
        pic.write_reg(0x28, AccessSize::U32, 1 << 2).unwrap();
        assert!(!pic.is_pending_for(CpuId(0)));
        assert_eq!(pic.read_reg(0x2C, AccessSize::U32).unwrap(), 0);

        // High bank IRQ 42 (BMAC -> bit 10 in high bank 0x10..0x1C) is edge-latched in Heathrow:
        // per-bit CLEAR clears EVENTS while preserving live LEVELS until device lowers its wire.
        pic.raise(line::BMAC);
        pic.write_reg(0x14, AccessSize::U32, 1 << 10).unwrap();
        assert!(pic.is_pending_for(CpuId(0)));
        assert_eq!(pic.acknowledge(CpuId(0)), Some(line::BMAC));
        pic.write_reg(0x18, AccessSize::U32, 1 << 10).unwrap();
        assert!(!pic.is_pending_for(CpuId(0)));
        assert_eq!(pic.read_reg(0x10, AccessSize::U32).unwrap(), 0);
        assert_eq!(pic.read_reg(0x1C, AccessSize::U32).unwrap(), 1 << 10);
        pic.lower(line::BMAC);
        assert_eq!(pic.read_reg(0x1C, AccessSize::U32).unwrap(), 0);
    }

    #[test]
    fn int_mclr_rising_edge_and_edge_level_latch_behave_accurately() {
        let pic = HeathrowIrq::new();

        // Raise onboard edge-latched IDE0 (IRQ 13) and unmask it.
        pic.raise(line::IDE0);
        pic.write_reg(0x24, AccessSize::U32, 1 << 13).unwrap();
        assert!(pic.is_pending_for(CpuId(0)));

        // Per-bit CLEAR clears EVENTS and CPU INT# even while IDE0 wire remains high in LEVELS
        // (matching AppleHeathrow::handleInterrupt deferring work to IOWorkLoop).
        pic.write_reg(0x28, AccessSize::U32, 0x1FF0_2000).unwrap();
        assert_eq!(pic.read_reg(0x20, AccessSize::U32).unwrap(), 0);
        assert_eq!(pic.read_reg(0x2C, AccessSize::U32).unwrap(), 1 << 13);
        assert!(!pic.is_pending_for(CpuId(0)));

        // Re-asserting an already-high wire does not re-latch EVENTS until a 0->1 rising edge.
        pic.raise(line::IDE0);
        assert_eq!(pic.read_reg(0x20, AccessSize::U32).unwrap(), 0);
        assert!(!pic.is_pending_for(CpuId(0)));
        pic.lower(line::IDE0);
        pic.raise(line::IDE0);
        assert_eq!(pic.read_reg(0x20, AccessSize::U32).unwrap(), 1 << 13);
        assert!(pic.is_pending_for(CpuId(0)));

        // Master clear (bit 31, INT_MCLR) also clears EVENTS while preserving LEVELS.
        pic.write_reg(0x28, AccessSize::U32, 0x8000_0000).unwrap();
        assert_eq!(pic.read_reg(0x20, AccessSize::U32).unwrap(), 0);
        assert_eq!(pic.read_reg(0x2C, AccessSize::U32).unwrap(), 1 << 13);
        assert!(!pic.is_pending_for(CpuId(0)));
        pic.lower(line::IDE0);

        // Edge/DBDMA pulse (IRQ 2) latches both EVENTS (once unmasked) and LEVELS until cleared.
        pic.write_reg(0x24, AccessSize::U32, 1 << 2).unwrap();
        pic.pulse(IrqId(2));
        assert_eq!(
            pic.read_reg(0x20, AccessSize::U32).unwrap() & (1 << 2),
            1 << 2
        );
        assert_eq!(
            pic.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << 2),
            1 << 2
        );
        pic.write_reg(0x28, AccessSize::U32, 1 << 2).unwrap();
        assert_eq!(pic.read_reg(0x20, AccessSize::U32).unwrap() & (1 << 2), 0);
        assert_eq!(pic.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << 2), 0);
    }
}
