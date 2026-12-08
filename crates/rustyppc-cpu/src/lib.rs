//! Multi-model `PowerPC` processor cores for `RustyPPC`.
//!
//! 32-bit `PowerPC` implementations share [`ppc`], with chip-specific profiles and
//! SPR definitions isolated in per-model submodules (starting with [`ppc::mpc750`]).
//! Future 64-bit cores will live in a sibling `ppc64` module under [`Cpu`].

pub mod ppc;

use rustyppc_core::irq::CpuId;
use rustyppc_core::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable};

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

    pub fn hard_reset(&mut self) {
        match self {
            Self::Ppc32(core) => core.hard_reset(),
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
