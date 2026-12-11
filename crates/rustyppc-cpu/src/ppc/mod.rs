//! Shared 32-bit `PowerPC` processor implementation (`MPCFPE32B`).

pub mod exception;
pub mod exec;
pub mod insn;
pub mod mmu;
pub mod mpc750;
pub mod profile;
pub mod spr;
pub mod state;
pub mod tlb;

use std::fmt;
use std::sync::Arc;

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::MemoryBus;
use rustyppc_core::irq::{CpuId, InterruptController};
use rustyppc_core::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::cpu::StepStatus;
use crate::ppc::exception::{DeliverOutcome, Exception, mcheck_srr1, msr};
use crate::ppc::exec::ExecOutcome;
use crate::ppc::insn::Insn;
use crate::ppc::tlb::SoftTlb;

const HID0_EMCP: u32 = 1 << 31;
const HID0_POWER_MODES: u32 = (1 << (31 - 8)) | (1 << (31 - 9)) | (1 << (31 - 10));
const IABR_BE: u32 = 1 << 1;
const IABR_TE: u32 = 1;

/// 32-bit `PowerPC` processor instance parameterized by a static chip profile.
#[derive(Clone)]
pub struct Ppc32Cpu {
    id: CpuId,
    profile: &'static crate::ppc::profile::Ppc32Profile,
    hid1_pll: u32,
    state: crate::ppc::state::Ppc32State,
    tlb: SoftTlb,
    mcp_pending: bool,
    smi_pending: bool,
    checkstop: bool,
    now: VirtTime,
    trace: Arc<dyn TraceSink>,
}

impl fmt::Debug for Ppc32Cpu {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Ppc32Cpu")
            .field("id", &self.id)
            .field("profile", &self.profile)
            .field("hid1_pll", &self.hid1_pll)
            .field("state", &self.state)
            .field("mcp_pending", &self.mcp_pending)
            .field("smi_pending", &self.smi_pending)
            .field("checkstop", &self.checkstop)
            .finish()
    }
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
            tlb: SoftTlb::new(),
            mcp_pending: false,
            smi_pending: false,
            checkstop: false,
            now: VirtTime::ZERO,
            trace: Arc::new(NullTrace),
        }
    }

    pub fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        self.trace = trace;
    }

    pub fn set_now(&mut self, now: VirtTime) {
        self.now = now;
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

    /// Returns mutable access to architectural state and invalidates the software TLB so direct
    /// mutations to `BAT`, `SR`, or `SDR1` take effect immediately.
    pub fn state_mut(&mut self) -> &mut crate::ppc::state::Ppc32State {
        self.tlb.invalidate_all();
        &mut self.state
    }

    /// Returns mutable references to architectural state and the software TLB without flushing
    /// cached translations (for JIT execution backends that maintain TLB coherence directly).
    #[inline(always)]
    pub fn jit_state_and_tlb_mut(&mut self) -> (&mut crate::ppc::state::Ppc32State, &mut SoftTlb) {
        (&mut self.state, &mut self.tlb)
    }

    #[inline(always)]
    pub fn tlb(&self) -> &SoftTlb {
        &self.tlb
    }

    #[inline(always)]
    pub fn tlb_mut(&mut self) -> &mut SoftTlb {
        &mut self.tlb
    }

    /// Returns `true` when the next step must be handled by the reference single-step path due to
    /// checkstop, pending asynchronous exceptions, low-power idle, `IABR`, or `MSR[SE|BE]` tracing.
    #[inline(always)]
    pub fn needs_interpreter_step<I: InterruptController + ?Sized>(&self, irq: &I) -> bool {
        if self.checkstop {
            return true;
        }
        if self.mcp_pending && (self.state.hid0 & HID0_EMCP) != 0 {
            return true;
        }
        if (self.state.msr & msr::EE) != 0
            && (self.smi_pending || self.state.dec_pending || irq.is_pending_for(self.id))
        {
            return true;
        }
        if (self.state.msr & msr::POW) != 0 && (self.state.hid0 & HID0_POWER_MODES) != 0 {
            return true;
        }
        if (self.state.iabr & IABR_BE) != 0 {
            return true;
        }
        (self.state.msr & (msr::SE | msr::BE)) != 0
    }

    /// Translates an instruction fetch address through the software TLB / MMU.
    #[inline]
    pub fn translate_fetch_phys<B: MemoryBus>(
        &mut self,
        ea: u32,
        bus: &mut B,
    ) -> Result<PhysAddr, Exception> {
        self.tlb
            .translate_fetch(&self.state, self.profile, ea, bus)
            .map_err(crate::ppc::exec::translate_err_to_exc)
    }

    /// Delivers a synchronous exception using the core's normal exception and trace pipeline.
    #[inline]
    pub fn deliver_exception(&mut self, exc: Exception, resume_pc: u32) -> StepStatus {
        self.deliver_and_retire(exc, resume_pc)
    }

    pub fn is_checkstop(&self) -> bool {
        self.checkstop
    }

    pub fn is_dec_pending(&self) -> bool {
        self.state.dec_pending
    }

    /// Drives the asynchronous `MCP#` (machine check) input pin (`MPC750UM §4.5.2`).
    pub fn set_mcp(&mut self, asserted: bool) {
        self.mcp_pending = asserted;
    }

    /// Drives the asynchronous `SMI#` (system management interrupt) input pin (`MPC750UM §4.5.15`).
    pub fn set_smi(&mut self, asserted: bool) {
        self.smi_pending = asserted;
    }

    /// Advances `TB` by `ticks` and decrements `DEC`, latching a pending Decrementer exception
    /// whenever `DEC` transitions across `0 -> 0xFFFF_FFFF` (`MPCFPE32B §2.3.13.1`, `§6.4.9`).
    #[inline]
    pub fn tick_timebase(&mut self, ticks: u64) {
        if ticks == 0 {
            return;
        }
        let old_dec = self.state.dec;
        self.state.tb = self.state.tb.wrapping_add(ticks);
        self.state.dec = old_dec.wrapping_sub(ticks as u32);
        if ticks > u64::from(old_dec) {
            self.state.dec_pending = true;
        }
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
        self.tlb.invalidate_all();
        self.tlb.reset_dcbz();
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
        let _ = crate::ppc::exception::deliver(&mut self.state, Exception::SystemReset, resume_pc);
    }

    /// Executes a single architectural step following `MPC750UM Table 4-3` exception priorities.
    #[inline]
    pub fn step<B: MemoryBus, I: InterruptController + ?Sized>(
        &mut self,
        bus: &mut B,
        irq: &I,
    ) -> StepStatus {
        if self.checkstop {
            return StepStatus::Checkstop;
        }

        // 1. Asynchronous exceptions (in strict hardware priority order).
        if self.mcp_pending && (self.state.hid0 & HID0_EMCP) != 0 {
            self.mcp_pending = false;
            return self.deliver_and_retire(
                Exception::MachineCheck {
                    srr1_flags: mcheck_srr1::MCP_PIN,
                },
                self.state.pc,
            );
        }

        if (self.state.msr & msr::EE) != 0 {
            if self.smi_pending {
                self.smi_pending = false;
                return self.deliver_and_retire(Exception::SystemManagement, self.state.pc);
            }
            if irq.is_pending_for(self.id) {
                return self.deliver_and_retire(Exception::ExternalInterrupt, self.state.pc);
            }
            if self.state.dec_pending {
                self.state.dec_pending = false;
                return self.deliver_and_retire(Exception::Decrementer, self.state.pc);
            }
        }

        // 2. Low-power Doze/Nap/Sleep state when no unmasked wake-up exception is pending.
        if (self.state.msr & msr::POW) != 0 && (self.state.hid0 & HID0_POWER_MODES) != 0 {
            return StepStatus::Idle;
        }

        // 3. Hardware Instruction Address Breakpoint (`IABR`, `MPC750UM §4.5.14`).
        let pc = self.state.pc;
        if (self.state.iabr & IABR_BE) != 0 {
            let te_matches =
                ((self.state.iabr & IABR_TE) != 0) == ((self.state.msr & msr::IR) != 0);
            if te_matches && (self.state.iabr & !3) == (pc & !3) {
                return self.deliver_and_retire(Exception::InstructionBreakpoint, pc);
            }
        }

        // 4. Instruction fetch (MMU translation + physical bus read).
        let fetch_pa = match self.tlb.translate_fetch(&self.state, self.profile, pc, bus) {
            Ok(pa) => pa,
            Err(err) => {
                let exc = crate::ppc::exec::translate_err_to_exc(err);
                return self.deliver_and_retire(exc, pc);
            }
        };
        let word = match bus.read_u32(fetch_pa) {
            Ok(w) => w,
            Err(fault) => {
                let exc = crate::ppc::exec::bus_fault_to_exc(fault);
                return self.deliver_and_retire(exc, pc);
            }
        };

        // 5. Decode and execute.
        let pre_msr = self.state.msr;
        let outcome = crate::ppc::exec::execute_with_tlb(
            &mut self.state,
            self.profile,
            pc,
            Insn(word),
            bus,
            &mut self.tlb,
        );
        let post_msr = self.state.msr;
        if ((pre_msr ^ post_msr) & (msr::IR | msr::DR)) != 0
            && self
                .trace
                .is_enabled(TraceSubsystem::MMU, TraceLevel::Debug)
        {
            let ir = u8::from((post_msr & msr::IR) != 0);
            let dr = u8::from((post_msr & msr::DR) != 0);
            self.trace.record(
                self.now,
                Some(self.id),
                TraceSubsystem::MMU,
                TraceLevel::Debug,
                TraceKind::Text(format!(
                    "MMU translation IR={ir} DR={dr} (pc={pc:#010X} msr={post_msr:#010X})"
                )),
            );
        }

        // 6. Commit PC, handle post-instruction Trace (`0x00D00`), and account cycles.
        match outcome {
            ExecOutcome::Next {
                cycles,
                trace_suppressed,
            } => {
                let next_pc = pc.wrapping_add(4);
                self.state.pc = next_pc;
                self.state.cycles = self.state.cycles.wrapping_add(u64::from(cycles));
                if !trace_suppressed && (pre_msr & msr::SE) != 0 {
                    let _ =
                        crate::ppc::exception::deliver(&mut self.state, Exception::Trace, next_pc);
                }
                StepStatus::Retired { cycles }
            }
            ExecOutcome::Branch {
                target_pc,
                cycles,
                is_branch,
                trace_suppressed,
            } => {
                self.state.pc = target_pc;
                self.state.cycles = self.state.cycles.wrapping_add(u64::from(cycles));
                let take_trace = !trace_suppressed
                    && ((pre_msr & msr::SE) != 0 || (is_branch && (pre_msr & msr::BE) != 0));
                if take_trace {
                    let _ = crate::ppc::exception::deliver(
                        &mut self.state,
                        Exception::Trace,
                        target_pc,
                    );
                }
                StepStatus::Retired { cycles }
            }
            ExecOutcome::Exception { exc, resume_pc } => self.deliver_and_retire(exc, resume_pc),
        }
    }

    fn deliver_and_retire(&mut self, exc: Exception, resume_pc: u32) -> StepStatus {
        let outcome = crate::ppc::exception::deliver(&mut self.state, exc, resume_pc);
        let level = match (&outcome, exc) {
            (DeliverOutcome::Checkstop, _) => TraceLevel::Error,
            (_, Exception::MachineCheck { .. }) => TraceLevel::Warn,
            _ => TraceLevel::Debug,
        };
        if self.trace.is_enabled(TraceSubsystem::EXC, level) {
            let vector_base = if (self.state.msr & msr::IP) != 0 {
                0xFFF0_0000
            } else {
                0x0000_0000
            };
            self.trace.record(
                self.now,
                Some(self.id),
                TraceSubsystem::EXC,
                level,
                TraceKind::Exception {
                    vector: vector_base | exc.vector_offset(),
                    srr0: self.state.srr0,
                    srr1: self.state.srr1,
                    dar: self.state.dar,
                    dsisr: self.state.dsisr,
                },
            );
        }
        match outcome {
            DeliverOutcome::Vectored => {
                self.state.cycles = self.state.cycles.wrapping_add(1);
                StepStatus::Retired { cycles: 1 }
            }
            DeliverOutcome::Checkstop => {
                self.checkstop = true;
                StepStatus::Checkstop
            }
        }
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
        self.tlb.invalidate_all();
        self.tlb.reset_dcbz();
        self.mcp_pending = reader.read_bool()?;
        self.smi_pending = reader.read_bool()?;
        self.checkstop = reader.read_bool()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use rustyppc_core::bus::{BusFault, BusResult};
    use rustyppc_core::irq::IrqId;

    use super::*;
    use crate::ppc::mpc750;

    struct DummyIrq {
        pending: bool,
    }

    impl Snapshotable for DummyIrq {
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

    impl InterruptController for DummyIrq {
        fn is_pending_for(&self, _cpu: CpuId) -> bool {
            self.pending
        }
        fn acknowledge(&mut self, _cpu: CpuId) -> Option<IrqId> {
            None
        }
        fn reset(&mut self, _hard: bool) {
            self.pending = false;
        }
    }

    struct MiniBus {
        base: u32,
        words: Vec<u32>,
    }

    impl MemoryBus for MiniBus {
        fn read_u8(&mut self, _addr: PhysAddr) -> BusResult<u8> {
            Err(BusFault::Unmapped)
        }
        fn read_u16(&mut self, _addr: PhysAddr) -> BusResult<u16> {
            Err(BusFault::Unmapped)
        }
        fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
            let pa = addr.as_u32();
            if pa < self.base || !(pa - self.base).is_multiple_of(4) {
                return Err(BusFault::TransferError);
            }
            let idx = ((pa - self.base) / 4) as usize;
            self.words.get(idx).copied().ok_or(BusFault::TransferError)
        }
        fn read_u64(&mut self, _addr: PhysAddr) -> BusResult<u64> {
            Err(BusFault::Unmapped)
        }
        fn write_u8(&mut self, _addr: PhysAddr, _val: u8) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u16(&mut self, _addr: PhysAddr, _val: u16) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u32(&mut self, _addr: PhysAddr, _val: u32) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u64(&mut self, _addr: PhysAddr, _val: u64) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
    }

    #[test]
    fn reservation_invalidation_uses_cache_line_granule() {
        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        cpu.state_mut().reservation = Some(0x0010_0040);

        cpu.invalidate_reservation(PhysAddr::from_u32(0x0010_0060));
        assert_eq!(cpu.state().reservation, Some(0x0010_0040));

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

    #[test]
    fn tick_timebase_latches_dec_on_zero_to_neg_one_edge() {
        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        // Hard reset starts with DEC = 0xFFFF_FFFF; decrementing by 10 must not latch yet.
        cpu.tick_timebase(10);
        assert!(!cpu.is_dec_pending());
        assert_eq!(cpu.state().tb, 10);
        assert_eq!(cpu.state().dec, 0xFFFF_FFF5);

        // Positive countdown reaching 0 does not latch; one more tick crosses 0 -> 0xFFFF_FFFF.
        cpu.state_mut().dec = 5;
        cpu.tick_timebase(5);
        assert_eq!(cpu.state().dec, 0);
        assert!(!cpu.is_dec_pending());

        cpu.tick_timebase(1);
        assert_eq!(cpu.state().dec, 0xFFFF_FFFF);
        assert!(cpu.is_dec_pending());
    }

    #[test]
    fn step_handles_idle_interrupt_priority_trace_and_checkstop() {
        let mut cpu = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        let mut bus = MiniBus {
            base: 0xFFF0_0100,
            // ori r3, r0, 0x1234 ; nop
            words: vec![(24 << 26) | (3 << 16) | 0x1234, 0x6000_0000],
        };
        let mut irq = DummyIrq { pending: false };

        // Execute ori r3, r0, 0x1234 with single-step trace enabled.
        cpu.state_mut().msr = msr::IP | msr::SE | msr::ME;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().gpr[3], 0x1234);
        assert_eq!(cpu.state().pc, 0xFFF0_0D00); // Trace vector
        assert_eq!(cpu.state().srr0, 0xFFF0_0104);

        // Enter low-power NAP mode -> Idle until woken by Decrementer.
        cpu.state_mut().pc = 0xFFF0_0104;
        cpu.state_mut().hid0 = 1 << (31 - 9); // NAP
        cpu.state_mut().msr = msr::IP | msr::POW | msr::EE | msr::ME;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Idle);

        // Latch DEC and assert INT# simultaneously: INT# has higher priority than DEC.
        cpu.state_mut().dec = 0;
        cpu.tick_timebase(1);
        irq.pending = true;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().pc, 0xFFF0_0500); // ExternalInterrupt wins over Decrementer
        assert!(cpu.is_dec_pending()); // DEC remains pending until delivered

        // Clear INT#, re-enable EE -> pending DEC now fires and clears dec_pending.
        irq.pending = false;
        cpu.state_mut().msr = msr::IP | msr::EE | msr::ME;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Retired { cycles: 1 });
        assert_eq!(cpu.state().pc, 0xFFF0_0900);
        assert!(!cpu.is_dec_pending());

        // Fetch from unmapped address with MSR[ME]=0 triggers hardware Checkstop.
        cpu.state_mut().msr = msr::IP;
        cpu.state_mut().pc = 0xDEAD_0000;
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Checkstop);
        assert!(cpu.is_checkstop());
        assert_eq!(cpu.step(&mut bus, &irq), StepStatus::Checkstop);
    }
}
