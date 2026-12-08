//! Shared 32-bit `PowerPC` processor implementation (`MPCFPE32B`).

pub mod exception;
pub mod mpc750;
pub mod profile;
pub mod state;

use rustyppc_core::irq::CpuId;
use rustyppc_core::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable};

/// 32-bit `PowerPC` processor instance parameterized by a static chip profile.
#[derive(Debug, Clone)]
pub struct Ppc32Cpu {
    id: CpuId,
    profile: &'static crate::ppc::profile::Ppc32Profile,
    hid1_pll: u32,
    state: crate::ppc::state::Ppc32State,
}

impl Ppc32Cpu {
    /// Creates a core initialized to its hard-reset register state (`MPC750UM Table 2-19`).
    ///
    /// `hid1_pll` encodes board-strap clock ratio pins reflected in `HID1` after reset.
    pub fn new(
        id: CpuId,
        profile: &'static crate::ppc::profile::Ppc32Profile,
        hid1_pll: u32,
    ) -> Self {
        let state = crate::ppc::state::Ppc32State::new(profile, hid1_pll);
        Self {
            id,
            profile,
            hid1_pll,
            state,
        }
    }

    pub fn id(&self) -> CpuId {
        self.id
    }

    pub fn profile(&self) -> &'static crate::ppc::profile::Ppc32Profile {
        self.profile
    }

    pub fn state(&self) -> &crate::ppc::state::Ppc32State {
        &self.state
    }

    pub fn state_mut(&mut self) -> &mut crate::ppc::state::Ppc32State {
        &mut self.state
    }

    pub fn hard_reset(&mut self) {
        self.state.hard_reset(self.profile, self.hid1_pll);
    }
}

impl Snapshotable for Ppc32Cpu {
    fn snapshot_id(&self) -> &'static str {
        self.state.snapshot_id()
    }

    fn snapshot_version(&self) -> u32 {
        self.state.snapshot_version()
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        self.state.save_state(writer)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.state.load_state(version, reader)
    }
}
