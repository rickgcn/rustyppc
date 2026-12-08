//! Shared 32-bit `PowerPC` processor implementation (`MPCFPE32B`).

pub mod exception;
pub mod exec;
pub mod insn;
pub mod mmu;
pub mod mpc750;
pub mod profile;
pub mod spr;
pub mod state;

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::irq::CpuId;
use rustyppc_core::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable};

/// 32-bit `PowerPC` processor instance parameterized by a static chip profile.
#[derive(Debug, Clone)]
pub struct Ppc32Cpu {
    id: CpuId,
    profile: &'static crate::ppc::profile::Ppc32Profile,
    hid1_pll: u32,
    state: crate::ppc::state::Ppc32State,
    mcp_pending: bool,
    smi_pending: bool,
    checkstop: bool,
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
            mcp_pending: false,
            smi_pending: false,
            checkstop: false,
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

    pub fn is_checkstop(&self) -> bool {
        self.checkstop
    }

    /// Drives the asynchronous `MCP#` (machine check) input pin (`MPC750UM §4.5.2`).
    pub fn set_mcp(&mut self, asserted: bool) {
        self.mcp_pending = asserted;
    }

    /// Drives the asynchronous `SMI#` (system management interrupt) input pin (`MPC750UM §4.5.15`).
    pub fn set_smi(&mut self, asserted: bool) {
        self.smi_pending = asserted;
    }

    /// Clears the core's `lwarx`/`stwcx.` reservation if `addr` falls within the reserved
    /// cache-line granule (`MPC750UM §3.3.5.3`).
    pub fn invalidate_reservation(&mut self, addr: PhysAddr) {
        if let Some(reserved) = self.state.reservation {
            let mask = !(u32::from(self.profile.cache_line_size) - 1);
            if (addr.as_u32() & mask) == (reserved & mask) {
                self.state.reservation = None;
            }
        }
    }

    pub fn hard_reset(&mut self) {
        self.state.hard_reset(self.profile, self.hid1_pll);
        self.mcp_pending = false;
        self.smi_pending = false;
        self.checkstop = false;
    }

    /// Asserts `SRESET`, vectoring to the system reset handler without clearing software-retained
    /// state such as `HID0[NHR]` (`MPC750UM §4.5.1`).
    pub fn soft_reset(&mut self) {
        let resume_pc = self.state.pc;
        self.checkstop = false;
        self.state.reservation = None;
        let _ = crate::ppc::exception::deliver(
            &mut self.state,
            crate::ppc::exception::Exception::SystemReset,
            resume_pc,
        );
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
        self.state.save_state(writer)?;
        writer.write_bool(self.mcp_pending)?;
        writer.write_bool(self.smi_pending)?;
        writer.write_bool(self.checkstop)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.state.load_state(version, reader)?;
        self.mcp_pending = reader.read_bool()?;
        self.smi_pending = reader.read_bool()?;
        self.checkstop = reader.read_bool()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ppc::exception::msr;
    use crate::ppc::mpc750;

    #[test]
    fn reservation_invalidation_uses_cache_line_granule() {
        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        cpu.state_mut().reservation = Some(0x0010_0040);

        // Adjacent 32-byte line does not clear reservation.
        cpu.invalidate_reservation(PhysAddr::from_u32(0x0010_0060));
        assert_eq!(cpu.state().reservation, Some(0x0010_0040));

        // Same 32-byte line clears reservation.
        cpu.invalidate_reservation(PhysAddr::from_u32(0x0010_005C));
        assert_eq!(cpu.state().reservation, None);
    }

    #[test]
    fn soft_reset_vectors_and_preserves_hid0_nhr() {
        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        let nhr = 1u32 << (31 - 15);
        cpu.state_mut().hid0 = nhr;
        cpu.state_mut().msr = msr::EE | msr::ME;
        cpu.state_mut().pc = 0x0001_2340;
        cpu.state_mut().reservation = Some(0x0000_1000);

        cpu.soft_reset();
        assert_eq!(cpu.state().pc, 0x0000_0100);
        assert_eq!(cpu.state().srr0, 0x0001_2340);
        assert_eq!(cpu.state().hid0, nhr);
        assert_eq!(cpu.state().reservation, None);
        assert!(!cpu.is_checkstop());
    }
}
