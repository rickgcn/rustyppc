//! Interrupt line identifiers and controller routing contracts.

/// Logical processor core identifier (`0` on uniprocessor machines).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct CpuId(pub u16);

/// Controller-defined hardware interrupt line index.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct IrqId(pub u16);

/// Device-facing interrupt output sink.
///
/// Methods take `&self` (`Send + Sync`) so multiple peripherals can share a handle
/// to the interrupt controller's atomic pending state without lock contention.
pub trait IrqSink: Send + Sync {
    /// Drives a level-sensitive interrupt line high (`true`) or low (`false`).
    fn set_level(&self, irq: IrqId, high: bool);

    /// Asserts an edge-triggered interrupt pulse on `irq`.
    fn pulse(&self, irq: IrqId);

    fn raise(&self, irq: IrqId) {
        self.set_level(irq, true);
    }

    fn lower(&self, irq: IrqId) {
        self.set_level(irq, false);
    }
}

/// System interrupt controller interface queried by CPU execution loops.
///
/// Abstracts both level/event register controllers (such as Apple Heathrow/Paddington)
/// and vectored SMP controllers (such as OpenPIC/MPIC).
pub trait InterruptController: crate::snapshot::Snapshotable + Send {
    /// Returns whether an unmasked external interrupt is currently pending for `cpu`.
    fn is_pending_for(&self, cpu: CpuId) -> bool;

    /// Performs an interrupt-acknowledge cycle for `cpu`, returning the highest-priority
    /// active line if supported by the controller, or `None` if no vector is pending.
    fn acknowledge(&mut self, cpu: CpuId) -> Option<IrqId>;

    fn reset(&mut self, hard: bool);
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

    use super::*;
    use crate::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable};

    struct MockIrq {
        level: AtomicBool,
        pulses: AtomicU32,
    }

    impl IrqSink for MockIrq {
        fn set_level(&self, _irq: IrqId, high: bool) {
            self.level.store(high, Ordering::Relaxed);
        }

        fn pulse(&self, _irq: IrqId) {
            self.pulses.fetch_add(1, Ordering::Relaxed);
        }
    }

    impl Snapshotable for MockIrq {
        fn snapshot_id(&self) -> &'static str {
            "test.irq"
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

    impl InterruptController for MockIrq {
        fn is_pending_for(&self, _cpu: CpuId) -> bool {
            self.level.load(Ordering::Relaxed)
        }

        fn acknowledge(&mut self, _cpu: CpuId) -> Option<IrqId> {
            self.is_pending_for(CpuId(0)).then_some(IrqId(1))
        }

        fn reset(&mut self, _hard: bool) {
            self.level.store(false, Ordering::Relaxed);
            self.pulses.store(0, Ordering::Relaxed);
        }
    }

    #[test]
    fn irq_sink_and_controller_contracts() {
        let mut ctrl = MockIrq {
            level: AtomicBool::new(false),
            pulses: AtomicU32::new(0),
        };
        (&ctrl as &dyn IrqSink).raise(IrqId(1));
        assert!(ctrl.is_pending_for(CpuId(0)));
        assert_eq!(ctrl.acknowledge(CpuId(0)), Some(IrqId(1)));
        (&ctrl as &dyn IrqSink).pulse(IrqId(1));
        assert_eq!(ctrl.pulses.load(Ordering::Relaxed), 1);
        (&ctrl as &dyn IrqSink).lower(IrqId(1));
        assert!(!ctrl.is_pending_for(CpuId(0)));

        let mut boxed: Box<dyn InterruptController> = Box::new(ctrl);
        boxed.reset(true);
        assert_eq!(boxed.acknowledge(CpuId(0)), None);
    }
}
