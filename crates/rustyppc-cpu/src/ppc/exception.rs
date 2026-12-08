//! `PowerPC` 32-bit `MSR` bit definitions and exception delivery (`MPCFPE32B §6`, `MPC750UM §4`).

use crate::ppc::state::Ppc32State;

const fn ppc_bit(msb0: u32) -> u32 {
    1 << (31 - msb0)
}

/// Machine State Register (`MSR`) bit definitions (`MPC750UM Table 4-4`, converted from MSB-0).
pub mod msr {
    use super::ppc_bit;

    pub const POW: u32 = ppc_bit(13);
    pub const ILE: u32 = ppc_bit(15);
    pub const EE: u32 = ppc_bit(16);
    pub const PR: u32 = ppc_bit(17);
    pub const FP: u32 = ppc_bit(18);
    pub const ME: u32 = ppc_bit(19);
    pub const FE0: u32 = ppc_bit(20);
    pub const SE: u32 = ppc_bit(21);
    pub const BE: u32 = ppc_bit(22);
    pub const FE1: u32 = ppc_bit(23);
    pub const IP: u32 = ppc_bit(25);
    pub const IR: u32 = ppc_bit(26);
    pub const DR: u32 = ppc_bit(27);
    /// Performance monitor marked mode (`MPC750`-specific).
    pub const PM: u32 = ppc_bit(29);
    pub const RI: u32 = ppc_bit(30);
    pub const LE: u32 = ppc_bit(31);

    /// `MSR` bits copied into `SRR1` on exception (`MSR[0, 5..=9, 16..=31]`, MSB-0).
    pub const SRR1_SAVE_MASK: u32 = 0x87C0_FFFF;

    /// `MSR` bits restored from `SRR1` by `rfi` (`MPCFPE32B p.473`, `MPC750UM Table 4-4`).
    ///
    /// Preserves `POW` (bit 13) and `ILE` (bit 15) while clearing reserved bit 24.
    pub const RFI_RESTORE_MASK: u32 = 0x87C0_FF7F;

    /// Implemented writable `MSR` bits on `MPC750` for `mtmsr` (`MPC750UM Table 4-4`).
    pub const WRITABLE_MASK: u32 =
        POW | ILE | EE | PR | FP | ME | FE0 | SE | BE | FE1 | IP | IR | DR | PM | RI | LE;
}

/// `SRR1` cause flags for Machine Check exceptions (`MPC750UM Table 2-2`).
pub mod mcheck_srr1 {
    use super::ppc_bit;

    pub const L2_DATA_PARITY: u32 = ppc_bit(11);
    pub const MCP_PIN: u32 = ppc_bit(12);
    pub const TEA: u32 = ppc_bit(13);
    pub const DATA_PARITY: u32 = ppc_bit(14);
    pub const ADDR_PARITY: u32 = ppc_bit(15);
}

/// `SRR1` cause flags for ISI exceptions (`MPCFPE32B Table 6-12`).
pub mod isi_srr1 {
    use super::ppc_bit;

    pub const NOT_FOUND: u32 = ppc_bit(1);
    pub const NO_EXEC_OR_GUARDED: u32 = ppc_bit(3);
    pub const PROTECTION: u32 = ppc_bit(4);
}

/// `SRR1` cause flags for Program exceptions (`MPCFPE32B Table 6-16`).
pub mod program_srr1 {
    use super::ppc_bit;

    pub const FP_ENABLED: u32 = ppc_bit(11);
    pub const ILLEGAL: u32 = ppc_bit(12);
    pub const PRIVILEGED: u32 = ppc_bit(13);
    pub const TRAP: u32 = ppc_bit(14);
    /// Set when `SRR0` holds the subsequent instruction address rather than the faulting one.
    pub const SUBSEQUENT: u32 = ppc_bit(15);
}

/// Architectural 32-bit `PowerPC` and `MPC750` exception vectors (`MPC750UM Table 4-2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Exception {
    /// Soft reset (`SRESET`, offset `0x00100`).
    SystemReset,
    /// Synchronous `TEA#` or asynchronous `MCP#` / parity error (offset `0x00200`).
    MachineCheck { srr1_flags: u32 },
    /// Data Storage Interrupt (offset `0x00300`).
    Dsi { dar: u32, dsisr: u32 },
    /// Instruction Storage Interrupt (offset `0x00400`).
    Isi { srr1_flags: u32 },
    /// External interrupt (`INT#`, offset `0x00500`).
    ExternalInterrupt,
    /// Alignment exception (offset `0x00600`).
    Alignment { dar: u32, dsisr: u32 },
    /// Program exception (offset `0x00700`).
    Program { srr1_flags: u32 },
    /// Floating-point unavailable (`MSR[FP] == 0`, offset `0x00800`).
    FpUnavailable,
    /// Decrementer exception (offset `0x00900`).
    Decrementer,
    /// System call (`sc`, offset `0x00C00`).
    SystemCall,
    /// Single-step or branch trace exception (offset `0x00D00`).
    Trace,
    /// Performance monitor interrupt (`MPC750`, offset `0x00F00`).
    PerfMonitor,
    /// Instruction address breakpoint (`MPC750` `IABR`, offset `0x01300`).
    InstructionBreakpoint,
    /// System management interrupt (`MPC750` `SMI#`, offset `0x01400`).
    SystemManagement,
    /// Thermal management interrupt (`MPC750`, offset `0x01700`).
    ThermalManagement,
}

impl Exception {
    pub const fn vector_offset(self) -> u32 {
        match self {
            Self::SystemReset => 0x00100,
            Self::MachineCheck { .. } => 0x00200,
            Self::Dsi { .. } => 0x00300,
            Self::Isi { .. } => 0x00400,
            Self::ExternalInterrupt => 0x00500,
            Self::Alignment { .. } => 0x00600,
            Self::Program { .. } => 0x00700,
            Self::FpUnavailable => 0x00800,
            Self::Decrementer => 0x00900,
            Self::SystemCall => 0x00C00,
            Self::Trace => 0x00D00,
            Self::PerfMonitor => 0x00F00,
            Self::InstructionBreakpoint => 0x01300,
            Self::SystemManagement => 0x01400,
            Self::ThermalManagement => 0x01700,
        }
    }

    const fn srr1_flags(self) -> u32 {
        match self {
            Self::MachineCheck { srr1_flags }
            | Self::Isi { srr1_flags }
            | Self::Program { srr1_flags } => srr1_flags,
            _ => 0,
        }
    }
}

/// Outcome of attempting to deliver an [`Exception`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeliverOutcome {
    /// Exception state was saved to `SRR0`/`SRR1` and `PC` jumped to the vector.
    Vectored,
    /// `MachineCheck` occurred with `MSR[ME] == 0`; processor enters checkstop (`MPC750UM §4.5.2`).
    Checkstop,
}

/// Delivers `exc` into `state`, saving `resume_pc` to `SRR0` and updating `SRR1`, `MSR`, and `PC`.
///
/// For synchronous faults, `resume_pc` is the faulting instruction's EA; for `sc` and `Trace`,
/// callers pass the subsequent instruction's EA (`MPC750UM §4.3`, `Table 4-10`).
pub fn deliver(state: &mut Ppc32State, exc: Exception, resume_pc: u32) -> DeliverOutcome {
    let old_msr = state.msr;
    if matches!(exc, Exception::MachineCheck { .. }) && (old_msr & msr::ME) == 0 {
        return DeliverOutcome::Checkstop;
    }

    state.srr0 = resume_pc;
    state.srr1 = (old_msr & msr::SRR1_SAVE_MASK) | exc.srr1_flags();

    match exc {
        Exception::Dsi { dar, dsisr } | Exception::Alignment { dar, dsisr } => {
            state.dar = dar;
            state.dsisr = dsisr;
        }
        _ => {}
    }

    let mut new_msr = old_msr & (msr::ILE | msr::ME | msr::IP);
    if matches!(exc, Exception::MachineCheck { .. }) {
        new_msr &= !msr::ME;
    }
    if (old_msr & msr::ILE) != 0 {
        new_msr |= msr::LE;
    }
    state.msr = new_msr;

    let base = if (old_msr & msr::IP) != 0 {
        0xFFF0_0000
    } else {
        0x0000_0000
    };
    state.pc = base | exc.vector_offset();
    DeliverOutcome::Vectored
}

/// Restores `MSR` and `PC` from `SRR1` and `SRR0` as defined for `rfi` (`MPCFPE32B p.473`).
///
/// Clears the low two bits of `SRR0` (`SRR0[0..29] || 0b00`) and leaves `MSR[POW]` and
/// `MSR[ILE]` unchanged. Privilege checking (`MSR[PR] == 0`) is enforced by instruction decode.
pub fn return_from_interrupt(state: &mut Ppc32State) {
    state.msr = (state.msr & !msr::RFI_RESTORE_MASK) | (state.srr1 & msr::RFI_RESTORE_MASK);
    state.pc = state.srr0 & !3;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ppc::mpc750;
    use crate::ppc::state::MSR_RESET_VALUE;

    #[test]
    fn msr_bits_match_manual_positions() {
        assert_eq!(msr::IP, MSR_RESET_VALUE);
        assert_eq!(msr::POW, 0x0004_0000);
        assert_eq!(msr::ILE, 0x0001_0000);
        assert_eq!(msr::EE, 0x0000_8000);
        assert_eq!(msr::PR, 0x0000_4000);
        assert_eq!(msr::FP, 0x0000_2000);
        assert_eq!(msr::ME, 0x0000_1000);
        assert_eq!(msr::IR, 0x0000_0020);
        assert_eq!(msr::DR, 0x0000_0010);
        assert_eq!(msr::LE, 0x0000_0001);
        assert_eq!(msr::WRITABLE_MASK, 0x0005_FF77);
    }

    #[test]
    fn deliver_dsi_and_rfi_roundtrip() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let orig_msr = msr::EE | msr::PR | msr::FP | msr::ME | msr::IR | msr::DR | msr::RI;
        state.msr = orig_msr;
        state.pc = 0x0010_0040;

        let outcome = deliver(
            &mut state,
            Exception::Dsi {
                dar: 0xDEAD_BEEF,
                dsisr: 0x4200_0000,
            },
            0x0010_0040,
        );
        assert_eq!(outcome, DeliverOutcome::Vectored);
        assert_eq!(state.pc, 0x0000_0300);
        assert_eq!(state.srr0, 0x0010_0040);
        assert_eq!(state.srr1, orig_msr);
        assert_eq!(state.dar, 0xDEAD_BEEF);
        assert_eq!(state.dsisr, 0x4200_0000);
        assert_eq!(state.msr, msr::ME);

        // Ensure rfi restores MSR bits, masks low 2 bits of SRR0, and keeps POW/ILE intact.
        state.srr0 |= 0b11;
        state.msr |= msr::ILE;
        return_from_interrupt(&mut state);
        assert_eq!(state.pc, 0x0010_0040);
        assert_eq!(state.msr, orig_msr | msr::ILE);
    }

    #[test]
    fn deliver_respects_ip_prefix_and_ile_copy() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        state.msr = msr::IP | msr::ILE | msr::EE | msr::ME | msr::POW;

        let outcome = deliver(&mut state, Exception::SystemCall, 0xFFF0_0204);
        assert_eq!(outcome, DeliverOutcome::Vectored);
        assert_eq!(state.pc, 0xFFF0_0C00);
        assert_eq!(state.srr0, 0xFFF0_0204);
        // POW and ILE are outside SRR1_SAVE_MASK (bits 10..=15 cleared in SRR1).
        assert_eq!(state.srr1, msr::IP | msr::EE | msr::ME);
        // POW cleared, LE copied from ILE, IP/ILE/ME preserved.
        assert_eq!(state.msr, msr::IP | msr::ILE | msr::ME | msr::LE);
    }

    #[test]
    fn machine_check_checkstops_when_me_clear_and_clears_me_when_set() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        state.msr = msr::IP;
        state.pc = 0xFFF0_0100;

        let outcome = deliver(
            &mut state,
            Exception::MachineCheck {
                srr1_flags: mcheck_srr1::TEA,
            },
            0xFFF0_0100,
        );
        assert_eq!(outcome, DeliverOutcome::Checkstop);
        assert_eq!(state.pc, 0xFFF0_0100);

        state.msr = msr::IP | msr::ME | msr::EE;
        let outcome = deliver(
            &mut state,
            Exception::MachineCheck {
                srr1_flags: mcheck_srr1::TEA,
            },
            0xFFF0_0108,
        );
        assert_eq!(outcome, DeliverOutcome::Vectored);
        assert_eq!(state.pc, 0xFFF0_0200);
        assert_eq!(state.srr1, (msr::IP | msr::ME | msr::EE) | mcheck_srr1::TEA);
        assert_eq!(state.msr, msr::IP); // ME cleared on Machine Check
    }

    #[test]
    fn isi_and_program_srr1_flags() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        state.msr = msr::ME | msr::IR;
        deliver(
            &mut state,
            Exception::Isi {
                srr1_flags: isi_srr1::NOT_FOUND,
            },
            0x0001_0000,
        );
        assert_eq!(state.pc, 0x0000_0400);
        assert_eq!(state.srr1, (msr::ME | msr::IR) | isi_srr1::NOT_FOUND);

        state.msr = msr::ME;
        deliver(
            &mut state,
            Exception::Program {
                srr1_flags: program_srr1::ILLEGAL,
            },
            0x0002_0000,
        );
        assert_eq!(state.pc, 0x0000_0700);
        assert_eq!(state.srr1, msr::ME | program_srr1::ILLEGAL);
    }
}
