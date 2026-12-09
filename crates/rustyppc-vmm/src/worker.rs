//! Single-VM deterministic worker thread owning the [`Machine`] and per-VM debug state.

use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, SyncSender};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use rustyppc_core::addr::EffAddr;
use rustyppc_core::irq::CpuId;
use rustyppc_cpu::cpu::{Cpu, StepStatus};
use rustyppc_debug::breakpoint::BreakpointSet;
use rustyppc_debug::gdb::{DebugTarget, GdbAction, GdbSession, StopReason};
use rustyppc_debug::inspect::{self, InspectError, WritePolicy};
use rustyppc_debug::trace::{TraceFilter, TraceLevel, TraceRing, TraceSubsystem};
use rustyppc_devices::input::HostInputEvent;
use rustyppc_machine::machine::{Machine, StepOutcome};
use rustyppc_machine::runtime::power::PowerRequest;

use crate::error::VmmError;
use crate::protocol::{GdbFeedOutput, IdlePolicy, VmId, VmOptions, VmTelemetry, VmmEvent};
use crate::snapshot::{SnapshotBlob, decode_machine, encode_machine};
use crate::state::VmState;

pub(crate) enum WorkerCommand {
    Start(SyncSender<Result<(), VmmError>>),
    Pause(SyncSender<Result<(), VmmError>>),
    Resume(SyncSender<Result<(), VmmError>>),
    StepOne(SyncSender<Result<StepOutcome, VmmError>>),
    Reset {
        hard: bool,
        reply: SyncSender<Result<(), VmmError>>,
    },
    PowerOff(SyncSender<Result<(), VmmError>>),
    SaveSnapshot(SyncSender<Result<SnapshotBlob, VmmError>>),
    RestoreSnapshot {
        blob: SnapshotBlob,
        reply: SyncSender<Result<(), VmmError>>,
    },
    Telemetry(SyncSender<VmTelemetry>),
    DumpTrace(SyncSender<String>),
    SetTraceFilter {
        filter: TraceFilter,
        reply: SyncSender<()>,
    },
    AddExecBreakpoint {
        addr: EffAddr,
        cpu: Option<CpuId>,
        reply: SyncSender<bool>,
    },
    RemoveExecBreakpoint {
        addr: EffAddr,
        cpu: Option<CpuId>,
        reply: SyncSender<bool>,
    },
    GdbFeed {
        bytes: Vec<u8>,
        reply: SyncSender<Result<GdbFeedOutput, VmmError>>,
    },
    Input(HostInputEvent),
    ExportNvram(SyncSender<Option<Vec<u8>>>),
    ExportPram(SyncSender<Option<Vec<u8>>>),
    Shutdown(SyncSender<()>),
}

struct WorkerDebugTarget<'a> {
    machine: &'a mut dyn Machine,
    breakpoints: &'a mut BreakpointSet,
}

impl DebugTarget for WorkerDebugTarget<'_> {
    fn cpu_ids(&self) -> Vec<CpuId> {
        self.machine.cpu_ids()
    }

    fn cpu(&self, id: CpuId) -> Option<&Cpu> {
        self.machine.cpu(id)
    }

    fn cpu_mut(&mut self, id: CpuId) -> Option<&mut Cpu> {
        self.machine.cpu_mut(id)
    }

    fn read_memory(&mut self, cpu: CpuId, ea: EffAddr, dst: &mut [u8]) -> Result<(), InspectError> {
        let (core, bus) = self
            .machine
            .cpu_and_bus_mut(cpu)
            .ok_or(InspectError::Bus(rustyppc_core::bus::BusFault::Unmapped))?;
        inspect::read_virtual(core, ea, dst, bus)
    }

    fn write_memory(
        &mut self,
        cpu: CpuId,
        ea: EffAddr,
        src: &[u8],
        policy: WritePolicy,
    ) -> Result<(), InspectError> {
        let (core, bus) = self
            .machine
            .cpu_and_bus_mut(cpu)
            .ok_or(InspectError::Bus(rustyppc_core::bus::BusFault::Unmapped))?;
        inspect::write_virtual(core, ea, src, policy, bus)
    }

    fn breakpoints_mut(&mut self) -> &mut BreakpointSet {
        self.breakpoints
    }
}

struct VmWorker {
    id: VmId,
    machine: Box<dyn Machine>,
    state: VmState,
    options: VmOptions,
    trace: TraceRing,
    breakpoints: BreakpointSet,
    gdb: GdbSession,
    retired_steps: u64,
    total_cycles: u64,
    idle_fast_forwards: u64,
    /// Skips execution-breakpoint check for one step when resuming from a breakpoint hit.
    skip_bp_once: bool,
    event_tx: Sender<VmmEvent>,
}

impl VmWorker {
    fn new(
        id: VmId,
        machine: Box<dyn Machine>,
        options: VmOptions,
        event_tx: Sender<VmmEvent>,
    ) -> Self {
        let trace = TraceRing::new(options.trace_capacity, options.trace_filter);
        Self {
            id,
            machine,
            state: VmState::Stopped,
            options,
            trace,
            breakpoints: BreakpointSet::new(),
            gdb: GdbSession::new(),
            retired_steps: 0,
            total_cycles: 0,
            idle_fast_forwards: 0,
            skip_bp_once: false,
            event_tx,
        }
    }

    fn set_state(&mut self, next: VmState) {
        if self.state != next {
            let from = self.state;
            self.state = next;
            self.trace.record_text(
                self.machine.now(),
                None,
                TraceSubsystem::VMM,
                TraceLevel::Info,
                format!("state {from} -> {next}"),
            );
            let _ = self.event_tx.send(VmmEvent::StateChanged {
                vm_id: self.id,
                from,
                to: next,
            });
        }
    }

    fn telemetry(&self) -> VmTelemetry {
        VmTelemetry {
            state: self.state,
            virtual_time: self.machine.now(),
            retired_steps: self.retired_steps,
            total_cycles: self.total_cycles,
            idle_fast_forwards: self.idle_fast_forwards,
        }
    }

    fn cpu_pc(&self, id: CpuId) -> Option<EffAddr> {
        match self.machine.cpu(id)? {
            Cpu::Ppc32(core) => Some(EffAddr::from_u32(core.state().pc)),
        }
    }

    fn check_exec_breakpoint(&self) -> Option<(CpuId, EffAddr)> {
        if !self.breakpoints.has_exec_breakpoints() {
            return None;
        }
        for cpu_id in self.machine.cpu_ids() {
            if let Some(pc) = self.cpu_pc(cpu_id)
                && self.breakpoints.matches_exec(cpu_id, pc)
            {
                return Some((cpu_id, pc));
            }
        }
        None
    }

    fn record_step_outcome(&mut self, out: StepOutcome) {
        if let StepStatus::Retired { cycles } = out.status {
            self.retired_steps = self.retired_steps.saturating_add(1);
            self.total_cycles = self.total_cycles.saturating_add(u64::from(cycles));
        }

        if let Some(req) = out.power {
            match req {
                PowerRequest::PowerOff => {
                    self.trace.record_text(
                        self.machine.now(),
                        Some(out.cpu),
                        TraceSubsystem::MACHINE,
                        TraceLevel::Info,
                        "guest requested power off",
                    );
                    if let Ok(next) = self.state.on_power_off() {
                        self.set_state(next);
                    }
                    let _ = self.event_tx.send(VmmEvent::PowerOff { vm_id: self.id });
                    return;
                }
                PowerRequest::HardReset => {
                    self.trace.record_text(
                        self.machine.now(),
                        Some(out.cpu),
                        TraceSubsystem::MACHINE,
                        TraceLevel::Info,
                        "guest requested hard reset",
                    );
                    self.machine.reset(true);
                    return;
                }
                PowerRequest::SoftReset => {
                    self.trace.record_text(
                        self.machine.now(),
                        Some(out.cpu),
                        TraceSubsystem::MACHINE,
                        TraceLevel::Info,
                        "guest requested soft reset",
                    );
                    self.machine.reset(false);
                    return;
                }
            }
        }

        if out.status == StepStatus::Checkstop {
            let pc_text = self
                .cpu_pc(out.cpu)
                .map_or_else(|| "unknown".to_owned(), |pc| format!("{pc}"));
            let reason = format!("hardware checkstop on cpu{} at {pc_text}", out.cpu.0);
            self.trace.record_text(
                self.machine.now(),
                Some(out.cpu),
                TraceSubsystem::EXC,
                TraceLevel::Error,
                reason.clone(),
            );
            if let Ok(next) = self.state.on_fault() {
                self.set_state(next);
            }
            let gdb_reply = self.gdb.notify_stop(StopReason::Fault { cpu: out.cpu });
            if !gdb_reply.is_empty() {
                let _ = self.event_tx.send(VmmEvent::GdbOutput {
                    vm_id: self.id,
                    bytes: gdb_reply,
                });
            }
            let trace_dump = self.trace.dump_string();
            let _ = self.event_tx.send(VmmEvent::Faulted {
                vm_id: self.id,
                cpu: out.cpu,
                reason,
                trace_dump,
            });
        }
    }

    /// Returns `true` when the worker thread should exit.
    fn handle_command(&mut self, cmd: WorkerCommand) -> bool {
        match cmd {
            WorkerCommand::Start(reply) => {
                let res = self.state.on_start().map(|next| self.set_state(next));
                let _ = reply.send(res);
            }
            WorkerCommand::Pause(reply) => {
                let res = self.state.on_pause().map(|next| self.set_state(next));
                let _ = reply.send(res);
            }
            WorkerCommand::Resume(reply) => {
                let res = self.state.on_resume().map(|next| {
                    self.set_state(next);
                });
                let _ = reply.send(res);
            }
            WorkerCommand::StepOne(reply) => {
                let res = self.state.on_step().map(|_| {
                    self.skip_bp_once = false;
                    let out = self.machine.step_one();
                    self.record_step_outcome(out);
                    out
                });
                let _ = reply.send(res);
            }
            WorkerCommand::Reset { hard, reply } => {
                let res = self.state.on_reset(hard).map(|next| {
                    self.machine.reset(hard);
                    if hard {
                        self.retired_steps = 0;
                        self.total_cycles = 0;
                        self.idle_fast_forwards = 0;
                        self.skip_bp_once = false;
                    }
                    self.set_state(next);
                });
                let _ = reply.send(res);
            }
            WorkerCommand::PowerOff(reply) => {
                let res = self.state.on_power_off().map(|next| {
                    self.set_state(next);
                    let _ = self.event_tx.send(VmmEvent::PowerOff { vm_id: self.id });
                });
                let _ = reply.send(res);
            }
            WorkerCommand::SaveSnapshot(reply) => {
                let res = self.state.begin_save().and_then(|saving| {
                    self.set_state(saving);
                    let encoded = encode_machine(self.machine.as_ref());
                    let back = self
                        .state
                        .finish_save()
                        .expect("Saving state must transition back cleanly");
                    self.set_state(back);
                    encoded
                });
                let _ = reply.send(res);
            }
            WorkerCommand::RestoreSnapshot { blob, reply } => {
                let prev = self.state;
                let res = self.state.begin_restore().and_then(|restoring| {
                    self.set_state(restoring);
                    match decode_machine(self.machine.as_mut(), &blob) {
                        Ok(()) => {
                            self.skip_bp_once = false;
                            let paused = self
                                .state
                                .finish_restore()
                                .expect("Restoring state must finish to Paused");
                            self.set_state(paused);
                            Ok(())
                        }
                        Err(err) => {
                            self.set_state(prev);
                            Err(err)
                        }
                    }
                });
                let _ = reply.send(res);
            }
            WorkerCommand::Telemetry(reply) => {
                let _ = reply.send(self.telemetry());
            }
            WorkerCommand::DumpTrace(reply) => {
                let _ = reply.send(self.trace.dump_string());
            }
            WorkerCommand::SetTraceFilter { filter, reply } => {
                self.trace.set_filter(filter);
                let _ = reply.send(());
            }
            WorkerCommand::AddExecBreakpoint { addr, cpu, reply } => {
                let added = self.breakpoints.add_exec(addr, cpu);
                let _ = reply.send(added);
            }
            WorkerCommand::RemoveExecBreakpoint { addr, cpu, reply } => {
                let removed = self.breakpoints.remove_exec(addr, cpu);
                let _ = reply.send(removed);
            }
            WorkerCommand::GdbFeed { bytes, reply } => {
                let res = self.handle_gdb_feed(&bytes);
                let _ = reply.send(res);
            }
            WorkerCommand::Input(event) => {
                self.machine.inject_input(event);
            }
            WorkerCommand::ExportNvram(reply) => {
                let _ = reply.send(self.machine.export_nvram());
            }
            WorkerCommand::ExportPram(reply) => {
                let _ = reply.send(self.machine.export_pram());
            }
            WorkerCommand::Shutdown(reply) => {
                let _ = reply.send(());
                return true;
            }
        }
        false
    }

    fn handle_gdb_feed(&mut self, bytes: &[u8]) -> Result<GdbFeedOutput, VmmError> {
        let feed = {
            let mut target = WorkerDebugTarget {
                machine: self.machine.as_mut(),
                breakpoints: &mut self.breakpoints,
            };
            self.gdb.feed(bytes, &mut target)
        };
        let mut outgoing = feed.outgoing;

        if let Some(action) = feed.action {
            match action {
                GdbAction::None => {}
                GdbAction::Continue { .. } => {
                    if self.state == VmState::Stopped {
                        self.set_state(self.state.on_start()?);
                    } else if self.state == VmState::Paused {
                        self.set_state(self.state.on_resume()?);
                    }
                }
                GdbAction::Step { cpu, .. } => {
                    if self.state == VmState::Stopped {
                        // Allow GDB single-stepping directly from Stopped into Paused.
                        self.set_state(VmState::Paused);
                    }
                    if self.state == VmState::Paused {
                        self.skip_bp_once = false;
                        let out = self.machine.step_one();
                        self.record_step_outcome(out);
                        let stop = if out.status == StepStatus::Checkstop {
                            StopReason::Fault { cpu: out.cpu }
                        } else {
                            StopReason::Trap { cpu }
                        };
                        outgoing.extend_from_slice(&self.gdb.notify_stop(stop));
                    }
                }
                GdbAction::Interrupt => {
                    if self.state == VmState::Running {
                        self.set_state(self.state.on_pause()?);
                    }
                    let cpu = self.machine.cpu_ids().first().copied().unwrap_or(CpuId(0));
                    outgoing
                        .extend_from_slice(&self.gdb.notify_stop(StopReason::Interrupt { cpu }));
                }
                GdbAction::Detach => {
                    if self.state == VmState::Paused {
                        self.set_state(self.state.on_resume()?);
                    }
                }
                GdbAction::Kill => {
                    if let Ok(next) = self.state.on_power_off() {
                        self.set_state(next);
                        let _ = self.event_tx.send(VmmEvent::PowerOff { vm_id: self.id });
                    }
                }
            }
        }

        Ok(GdbFeedOutput {
            outgoing,
            state: self.state,
        })
    }

    fn run_slice(&mut self, cmd_rx: &Receiver<WorkerCommand>) -> bool {
        let budget = self.options.run_quantum.max(1);
        for _ in 0..budget {
            if self.state != VmState::Running {
                return false;
            }

            if self.skip_bp_once {
                self.skip_bp_once = false;
            } else if let Some((cpu, pc)) = self.check_exec_breakpoint() {
                self.skip_bp_once = true;
                self.trace.record_text(
                    self.machine.now(),
                    Some(cpu),
                    TraceSubsystem::CPU,
                    TraceLevel::Info,
                    format!("execution breakpoint hit at {pc}"),
                );
                if let Ok(paused) = self.state.on_pause() {
                    self.set_state(paused);
                }
                let gdb_reply = self.gdb.notify_stop(StopReason::Trap { cpu });
                if !gdb_reply.is_empty() {
                    let _ = self.event_tx.send(VmmEvent::GdbOutput {
                        vm_id: self.id,
                        bytes: gdb_reply,
                    });
                }
                let _ = self.event_tx.send(VmmEvent::BreakpointHit {
                    vm_id: self.id,
                    cpu,
                    pc,
                });
                return false;
            }

            let out = self.machine.step_one();
            self.record_step_outcome(out);

            if self.state != VmState::Running {
                return false;
            }

            if out.status == StepStatus::Idle {
                return self.handle_idle(cmd_rx);
            }
        }
        false
    }

    fn handle_idle(&mut self, cmd_rx: &Receiver<WorkerCommand>) -> bool {
        let now = self.machine.now();
        let next_wake = self.machine.next_wakeup();

        match (self.options.idle_policy, next_wake) {
            (IdlePolicy::InstantFastForward, Some(wake)) => {
                self.idle_fast_forwards = self.idle_fast_forwards.saturating_add(1);
                self.machine.advance_idle(wake);
                false
            }
            (IdlePolicy::InstantFastForward, None) => {
                // No timer scheduled while idle: wait briefly for an external command to avoid spinning.
                match cmd_rx.recv_timeout(Duration::from_millis(1)) {
                    Ok(cmd) => self.handle_command(cmd),
                    Err(RecvTimeoutError::Timeout) => false,
                    Err(RecvTimeoutError::Disconnected) => true,
                }
            }
            (IdlePolicy::RealtimePark { max_park }, Some(wake)) => {
                let delta_ns = wake.checked_sub(now).unwrap_or(0);
                let park_dur = Duration::from_nanos(delta_ns).min(max_park);
                match cmd_rx.recv_timeout(park_dur) {
                    Ok(cmd) => self.handle_command(cmd),
                    Err(RecvTimeoutError::Timeout) => {
                        let advance_ns = park_dur.as_nanos().min(u128::from(u64::MAX)) as u64;
                        let target = now.saturating_add(advance_ns).min(wake);
                        self.idle_fast_forwards = self.idle_fast_forwards.saturating_add(1);
                        self.machine.advance_idle(target);
                        false
                    }
                    Err(RecvTimeoutError::Disconnected) => true,
                }
            }
            (IdlePolicy::RealtimePark { max_park }, None) => match cmd_rx.recv_timeout(max_park) {
                Ok(cmd) => self.handle_command(cmd),
                Err(RecvTimeoutError::Timeout) => false,
                Err(RecvTimeoutError::Disconnected) => true,
            },
        }
    }

    fn run(mut self, cmd_rx: Receiver<WorkerCommand>) {
        loop {
            if self.state != VmState::Running {
                match cmd_rx.recv() {
                    Ok(cmd) => {
                        if self.handle_command(cmd) {
                            break;
                        }
                    }
                    Err(_) => break,
                }
                continue;
            }

            // Drain any pending control commands before running the next instruction slice.
            let mut should_exit = false;
            while let Ok(cmd) = cmd_rx.try_recv() {
                if self.handle_command(cmd) {
                    should_exit = true;
                    break;
                }
            }
            if should_exit {
                break;
            }

            if self.state == VmState::Running && self.run_slice(&cmd_rx) {
                break;
            }
        }
    }
}

pub(crate) fn spawn_worker(
    id: VmId,
    machine: Box<dyn Machine>,
    options: VmOptions,
) -> (Sender<WorkerCommand>, Receiver<VmmEvent>, JoinHandle<()>) {
    let (cmd_tx, cmd_rx) = mpsc::channel();
    let (event_tx, event_rx) = mpsc::channel();
    let worker = VmWorker::new(id, machine, options, event_tx);
    let join = thread::Builder::new()
        .name(format!("rustyppc-{id}"))
        .spawn(move || worker.run(cmd_rx))
        .expect("failed to spawn VM worker thread");
    (cmd_tx, event_rx, join)
}
