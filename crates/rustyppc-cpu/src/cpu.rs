//! Top-level processor wrapper and execution step status shared across `PowerPC` word sizes.

use std::sync::Arc;

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::MemoryBus;
use rustyppc_core::irq::{CpuId, InterruptController};
use rustyppc_core::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::TraceSink;

/// Result of executing a single architectural step on a [`Cpu`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepStatus {
    /// Completed one instruction (or delivered an exception), consuming `cycles` core cycles.
    Retired { cycles: u32 },
    /// Core is in a low-power mode (`MSR[POW] == 1`) with no wake-up condition pending.
    Idle,
    /// Core entered hardware checkstop (`MSR[ME] == 0` on Machine Check).
    Checkstop,
}

/// Closed top-level CPU wrapper isolating 32-bit and future 64-bit `PowerPC` cores.
///
/// Boxing concrete core variants keeps the enum compact while allowing monomorphized
/// `MemoryBus` execution paths without `dyn` dispatch per memory access.
#[derive(Debug)]
pub enum Cpu {
    Ppc32(Box<crate::ppc::Ppc32Cpu>),
}

impl Cpu {
    pub fn ppc32(core: crate::ppc::Ppc32Cpu) -> Self {
        Self::Ppc32(Box::new(core))
    }

    pub fn id(&self) -> CpuId {
        match self {
            Self::Ppc32(core) => core.id(),
        }
    }

    pub fn is_checkstop(&self) -> bool {
        match self {
            Self::Ppc32(core) => core.is_checkstop(),
        }
    }

    pub fn set_mcp(&mut self, asserted: bool) {
        match self {
            Self::Ppc32(core) => core.set_mcp(asserted),
        }
    }

    pub fn set_smi(&mut self, asserted: bool) {
        match self {
            Self::Ppc32(core) => core.set_smi(asserted),
        }
    }

    pub fn tick_timebase(&mut self, ticks: u64) {
        match self {
            Self::Ppc32(core) => core.tick_timebase(ticks),
        }
    }

    #[inline]
    pub fn step<B: MemoryBus, I: InterruptController + ?Sized>(
        &mut self,
        bus: &mut B,
        irq: &I,
    ) -> StepStatus {
        match self {
            Self::Ppc32(core) => core.step(bus, irq),
        }
    }

    pub fn invalidate_reservation(&mut self, addr: PhysAddr) {
        match self {
            Self::Ppc32(core) => core.invalidate_reservation(addr),
        }
    }

    pub fn hard_reset(&mut self) {
        match self {
            Self::Ppc32(core) => core.hard_reset(),
        }
    }

    pub fn soft_reset(&mut self) {
        match self {
            Self::Ppc32(core) => core.soft_reset(),
        }
    }

    pub fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        match self {
            Self::Ppc32(core) => core.set_trace(trace),
        }
    }

    pub fn set_now(&mut self, now: VirtTime) {
        match self {
            Self::Ppc32(core) => core.set_now(now),
        }
    }
}

impl Snapshotable for Cpu {
    fn snapshot_id(&self) -> &'static str {
        match self {
            Self::Ppc32(core) => core.snapshot_id(),
        }
    }

    fn snapshot_version(&self) -> u32 {
        match self {
            Self::Ppc32(core) => core.snapshot_version(),
        }
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        match self {
            Self::Ppc32(core) => core.save_state(writer),
        }
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        match self {
            Self::Ppc32(core) => core.load_state(version, reader),
        }
    }
}
