//! Single-VM deterministic worker thread owning the [`Machine`] and per-VM debug state.

use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, SyncSender};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use rustyppc_core::addr::EffAddr;
use rustyppc_core::irq::CpuId;
use rustyppc_core::time::VirtTime;
use rustyppc_cpu::cpu::{Cpu, StepStatus};
use rustyppc_cpu::inspect::{self, WritePolicy};
use rustyppc_debug::breakpoint::BreakpointSet;
use rustyppc_debug::gdb::{
    DebugError, DebugTarget, GdbAction, GdbSession, MemoryWritePolicy, StopReason,
};
use rustyppc_debug::trace::{TraceChannel, TraceKind, TraceLevel, TraceSink, TraceSubsystem};
use rustyppc_devices::input::HostInputEvent;
use rustyppc_devices::net::NetBackend;
use rustyppc_devices::storage::BlockBackend;
use rustyppc_machine::machine::{BatchOutcome, Machine, StepOutcome};
use rustyppc_machine::runtime::power::PowerRequest;

use crate::audio::AudioChannel;
use crate::display::DisplayChannel;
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
    InsertMedia {
        slot_id: String,
        backend: Box<dyn BlockBackend>,
        reply: SyncSender<Result<(), VmmError>>,
    },
    EjectMedia {
        slot_id: String,
        reply: SyncSender<Result<(), VmmError>>,
    },
    ReplaceNetBackend {
        slot_id: String,
        backend: Box<dyn NetBackend>,
        reply: SyncSender<Result<(), VmmError>>,
    },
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

    fn target_xml(&self) -> &str {
        inspect::ppc32_gdb_target_xml()
    }

    fn read_all_regs(&self, cpu: CpuId) -> Result<Vec<u8>, DebugError> {
        let core = self.machine.cpu(cpu).ok_or(DebugError::UnknownCpu)?;
        Ok(inspect::gdb_read_all_regs(core))
    }

    fn write_all_regs(&mut self, cpu: CpuId, raw: &[u8]) -> Result<(), DebugError> {
        let core = self.machine.cpu_mut(cpu).ok_or(DebugError::UnknownCpu)?;
        if inspect::gdb_write_all_regs(core, raw) {
            Ok(())
        } else {
            Err(DebugError::InvalidRegister)
        }
    }

    fn read_reg(&self, cpu: CpuId, regnum: u32) -> Result<Vec<u8>, DebugError> {
        let core = self.machine.cpu(cpu).ok_or(DebugError::UnknownCpu)?;
        inspect::gdb_read_reg(core, regnum).ok_or(DebugError::InvalidRegister)
    }

    fn write_reg(&mut self, cpu: CpuId, regnum: u32, raw: &[u8]) -> Result<(), DebugError> {
        let core = self.machine.cpu_mut(cpu).ok_or(DebugError::UnknownCpu)?;
        if inspect::gdb_write_reg(core, regnum, raw) {
            Ok(())
        } else {
            Err(DebugError::InvalidRegister)
        }
    }

    fn set_pc(&mut self, cpu: CpuId, addr: EffAddr) -> Result<(), DebugError> {
        let core = self.machine.cpu_mut(cpu).ok_or(DebugError::UnknownCpu)?;
        inspect::gdb_set_pc(core, addr);
        Ok(())
    }

    fn read_memory(&mut self, cpu: CpuId, ea: EffAddr, dst: &mut [u8]) -> Result<(), DebugError> {
        let (core, bus) = self
            .machine
            .cpu_and_bus_mut(cpu)
            .ok_or(DebugError::UnknownCpu)?;
        inspect::read_virtual(core, ea, dst, bus).map_err(|_| DebugError::MemoryFault)
    }

    fn write_memory(
        &mut self,
        cpu: CpuId,
        ea: EffAddr,
        src: &[u8],
        policy: MemoryWritePolicy,
    ) -> Result<(), DebugError> {
        let (core, bus) = self
            .machine
            .cpu_and_bus_mut(cpu)
            .ok_or(DebugError::UnknownCpu)?;
        let cpu_policy = match policy {
            MemoryWritePolicy::EnforceGuest => WritePolicy::EnforceGuest,
            MemoryWritePolicy::BypassProtection => WritePolicy::BypassProtection,
        };
        inspect::write_virtual(core, ea, src, cpu_policy, bus).map_err(|_| DebugError::MemoryFault)
    }

    fn breakpoints_mut(&mut self) -> &mut BreakpointSet {
        self.breakpoints
    }
}

/// Minimum virtual-ahead lead before parking the worker thread during [`IdlePolicy::RealtimePark`].
///
/// Wall-clock pacing only decides whether the host thread sleeps to throttle virtual time to 1x;
/// `advance_idle` itself always steps by deterministic virtual-time bounds. Coalescing leads under
/// `2 ms` keeps Windows timer quantization (up to `15.6 ms`) from stalling sub-millisecond naps.
const MIN_REALTIME_PARK_NS: u128 = 2_000_000;

/// Maximum lag behind wall-clock time tolerated before re-anchoring the idle pacer, preventing
/// large virtual-time catch-up jumps after prolonged busy periods running below 1x real time.
const MAX_IDLE_BEHIND_NS: u128 = 50_000_000;

struct VmWorker {
    id: VmId,
    machine: Box<dyn Machine>,
    display: Option<DisplayChannel>,
    audio: Option<AudioChannel>,
    state: VmState,
    options: VmOptions,
    trace: TraceChannel,
    breakpoints: BreakpointSet,
    gdb: GdbSession,
    retired_steps: u64,
    total_cycles: u64,
    idle_fast_forwards: u64,
    last_sample_wall: Instant,
    last_sample_virt: VirtTime,
    idle_wall_anchor: Instant,
    idle_virt_anchor: VirtTime,
    last_sample_steps: u64,
    last_sample_frames: u64,
    guest_fps_x10: u32,
    speed_percent: u32,
    mips_x10: u32,
    /// Skips execution-breakpoint check for one step when resuming from a breakpoint hit.
    skip_bp_once: bool,
    event_tx: Sender<VmmEvent>,
}

impl VmWorker {
    fn new(
        id: VmId,
        machine: Box<dyn Machine>,
        display: Option<DisplayChannel>,
        audio: Option<AudioChannel>,
        trace: TraceChannel,
        options: VmOptions,
        event_tx: Sender<VmmEvent>,
    ) -> Self {
        let init_virt = machine.now();
        let init_wall = Instant::now();
        let init_frames = display.as_ref().map_or(0, DisplayChannel::presented_frames);
        Self {
            id,
            machine,
            display,
            audio,
            state: VmState::Stopped,
            options,
            trace,
            breakpoints: BreakpointSet::new(),
            gdb: GdbSession::new(),
            retired_steps: 0,
            total_cycles: 0,
            idle_fast_forwards: 0,
            last_sample_wall: init_wall,
            last_sample_virt: init_virt,
            idle_wall_anchor: init_wall,
            idle_virt_anchor: init_virt,
            last_sample_steps: 0,
            last_sample_frames: init_frames,
            guest_fps_x10: 0,
            speed_percent: 0,
            mips_x10: 0,
            skip_bp_once: false,
            event_tx,
        }
    }

    fn display_presented_frames(&self) -> u64 {
        self.display
            .as_ref()
            .map_or(0, DisplayChannel::presented_frames)
    }

    fn reset_rate_window(&mut self, clear_rates: bool) {
        let now_wall = Instant::now();
        let now_virt = self.machine.now();
        self.last_sample_wall = now_wall;
        self.last_sample_virt = now_virt;
        self.idle_wall_anchor = now_wall;
        self.idle_virt_anchor = now_virt;
        self.last_sample_steps = self.retired_steps;
        self.last_sample_frames = self.display_presented_frames();
        if clear_rates {
            self.guest_fps_x10 = 0;
            self.speed_percent = 0;
            self.mips_x10 = 0;
        }
    }

    fn update_rates(&mut self, elapsed: Duration) {
        let elapsed_ns = elapsed.as_nanos().max(1);
        let cur_virt = self.machine.now();
        let cur_frames = self.display_presented_frames();
        let virt_delta = cur_virt.checked_sub(self.last_sample_virt).unwrap_or(0);
        let steps_delta = self.retired_steps.saturating_sub(self.last_sample_steps);
        let frames_delta = cur_frames.saturating_sub(self.last_sample_frames);

        self.speed_percent =
            ((u128::from(virt_delta) * 100) / elapsed_ns).min(u128::from(u32::MAX)) as u32;
        self.mips_x10 =
            ((u128::from(steps_delta) * 10_000) / elapsed_ns).min(u128::from(u32::MAX)) as u32;
        self.guest_fps_x10 = ((u128::from(frames_delta) * 10_000_000_000) / elapsed_ns)
            .min(u128::from(u32::MAX)) as u32;

        self.last_sample_wall = Instant::now();
        self.last_sample_virt = cur_virt;
        self.last_sample_steps = self.retired_steps;
        self.last_sample_frames = cur_frames;
    }

    fn maybe_emit_telemetry(&mut self) {
        let Some(interval) = self.options.telemetry_interval else {
            return;
        };
        if self.state != VmState::Running {
            return;
        }
        let elapsed = self.last_sample_wall.elapsed();
        if elapsed < interval {
            return;
        }
        self.update_rates(elapsed);
        let telemetry = self.telemetry();
        let _ = self.event_tx.send(VmmEvent::Telemetry {
            vm_id: self.id,
            telemetry,
        });
    }

    fn set_state(&mut self, next: VmState) {
        if self.state != next {
            let from = self.state;
            self.state = next;
            if next == VmState::Running {
                self.reset_rate_window(false);
            } else {
                self.reset_rate_window(true);
                if let Some(ref audio) = self.audio {
                    audio.clear();
                }
            }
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
            presented_frames: self.display_presented_frames(),
            display_resolution: self.display.as_ref().and_then(DisplayChannel::resolution),
            guest_fps_x10: self.guest_fps_x10,
            speed_percent: self.speed_percent,
            mips_x10: self.mips_x10,
            storage_io_ops: self.machine.storage_io_ops(),
            hdd_io_ops: self.machine.hdd_io_ops(),
            cd_io_ops: self.machine.cd_io_ops(),
            fdd_io_ops: self.machine.fdd_io_ops(),
            net_io_ops: self.machine.net_io_ops(),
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

    fn handle_post_execution(
        &mut self,
        cpu: CpuId,
        status: StepStatus,
        power: Option<PowerRequest>,
    ) {
        if let Some(req) = power {
            match req {
                PowerRequest::PowerOff => {
                    self.trace.record_text(
                        self.machine.now(),
                        Some(cpu),
                        TraceSubsystem::MACHINE,
                        TraceLevel::Info,
                        "guest requested power off".to_owned(),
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
                        Some(cpu),
                        TraceSubsystem::MACHINE,
                        TraceLevel::Info,
                        "guest requested hard reset".to_owned(),
                    );
                    self.machine.reset(true);
                    return;
                }
                PowerRequest::SoftReset => {
                    self.trace.record_text(
                        self.machine.now(),
                        Some(cpu),
                        TraceSubsystem::MACHINE,
                        TraceLevel::Info,
                        "guest requested soft reset".to_owned(),
                    );
                    self.machine.reset(false);
                    return;
                }
            }
        }

        if status == StepStatus::Checkstop {
            let pc_text = self
                .cpu_pc(cpu)
                .map_or_else(|| "unknown".to_owned(), |pc| format!("{pc}"));
            let reason = format!("hardware checkstop on cpu{} at {pc_text}", cpu.0);
            self.trace.record_text(
                self.machine.now(),
                Some(cpu),
                TraceSubsystem::EXC,
                TraceLevel::Error,
                reason.clone(),
            );
            if let Ok(next) = self.state.on_fault() {
                self.set_state(next);
            }
            let gdb_reply = self.gdb.notify_stop(StopReason::Fault { cpu });
            if !gdb_reply.is_empty() {
                let _ = self.event_tx.send(VmmEvent::GdbOutput {
                    vm_id: self.id,
                    bytes: gdb_reply,
                });
            }
            let trace_dump = self.trace.dump_string();
            let _ = self.event_tx.send(VmmEvent::Faulted {
                vm_id: self.id,
                cpu,
                reason,
                trace_dump,
            });
        }
        for slot_id in self.machine.take_guest_ejected_slots() {
            self.trace.record_text(
                self.machine.now(),
                None,
                TraceSubsystem::STORAGE,
                TraceLevel::Info,
                format!("guest ejected media from slot '{slot_id}'"),
            );
            let _ = self.event_tx.send(VmmEvent::MediaEjected {
                vm_id: self.id,
                slot_id,
            });
        }
    }

    fn record_step_outcome(&mut self, out: StepOutcome) {
        if let StepStatus::Retired { cycles } = out.status {
            self.retired_steps = self.retired_steps.saturating_add(1);
            self.total_cycles = self.total_cycles.saturating_add(u64::from(cycles));
        }
        self.handle_post_execution(out.cpu, out.status, out.power);
    }

    fn record_batch_outcome(&mut self, out: BatchOutcome) {
        self.retired_steps = self
            .retired_steps
            .saturating_add(u64::from(out.steps_retired));
        self.total_cycles = self.total_cycles.saturating_add(out.cycles_retired);
        self.handle_post_execution(out.cpu, out.last_status, out.power);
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
                if self.state == VmState::Running {
                    let elapsed = self.last_sample_wall.elapsed();
                    if elapsed >= Duration::from_millis(50) {
                        self.update_rates(elapsed);
                    }
                }
                let _ = reply.send(self.telemetry());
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
            WorkerCommand::InsertMedia {
                slot_id,
                backend,
                reply,
            } => {
                let res = self
                    .machine
                    .insert_media(&slot_id, backend)
                    .map_err(VmmError::Storage);
                let _ = reply.send(res);
            }
            WorkerCommand::EjectMedia { slot_id, reply } => {
                let res = self
                    .machine
                    .eject_media(&slot_id)
                    .map_err(VmmError::Storage);
                let _ = reply.send(res);
            }
            WorkerCommand::ReplaceNetBackend {
                slot_id,
                backend,
                reply,
            } => {
                let res = self
                    .machine
                    .replace_net_backend(&slot_id, backend)
                    .map_err(VmmError::Network);
                let _ = reply.send(res);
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
        if !self.skip_bp_once
            && !self.breakpoints.has_exec_breakpoints()
            && !self
                .trace
                .is_enabled(TraceSubsystem::CPU, TraceLevel::Trace)
        {
            let batch = self.machine.step_batch(budget);
            self.record_batch_outcome(batch);
            if self.state != VmState::Running {
                return false;
            }
            if batch.last_status == StepStatus::Idle {
                return self.handle_idle(cmd_rx);
            }
            return false;
        }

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

            let insn_trace = if self
                .trace
                .is_enabled(TraceSubsystem::CPU, TraceLevel::Trace)
            {
                let cpu = self.machine.cpu_ids().first().copied().unwrap_or(CpuId(0));
                self.cpu_pc(cpu).map(|pc| {
                    let mut word_bytes = [0u8; 4];
                    let word = if let Some((core, bus)) = self.machine.cpu_and_bus_mut(cpu)
                        && inspect::read_virtual(core, pc, &mut word_bytes, bus).is_ok()
                    {
                        u32::from_be_bytes(word_bytes)
                    } else {
                        0
                    };
                    (self.machine.now(), cpu, pc.as_u32(), word)
                })
            } else {
                None
            };

            let out = self.machine.step_one();
            if let Some((ts, cpu, pc, word)) = insn_trace
                && matches!(out.status, StepStatus::Retired { .. })
            {
                self.trace.record(
                    ts,
                    Some(cpu),
                    TraceSubsystem::CPU,
                    TraceLevel::Trace,
                    TraceKind::Insn { pc, word },
                );
            }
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
                // Host-side pacing only: wall time decides whether the worker thread sleeps,
                // never what virtual timestamp `advance_idle` steps to.
                let wall_now = Instant::now();
                let wall_elapsed_ns = wall_now
                    .saturating_duration_since(self.idle_wall_anchor)
                    .as_nanos();
                let virt_elapsed_ns = now.checked_sub(self.idle_virt_anchor).map_or(0, u128::from);
                if wall_elapsed_ns > virt_elapsed_ns.saturating_add(MAX_IDLE_BEHIND_NS) {
                    self.idle_wall_anchor = wall_now;
                    self.idle_virt_anchor = now;
                } else {
                    let ahead_ns = virt_elapsed_ns.saturating_sub(wall_elapsed_ns);
                    if ahead_ns >= MIN_REALTIME_PARK_NS && !max_park.is_zero() {
                        let park_ns =
                            ahead_ns.min(max_park.as_nanos()).min(u128::from(u64::MAX)) as u64;
                        return match cmd_rx.recv_timeout(Duration::from_nanos(park_ns)) {
                            Ok(cmd) => self.handle_command(cmd),
                            Err(RecvTimeoutError::Timeout) => false,
                            Err(RecvTimeoutError::Disconnected) => true,
                        };
                    }
                }

                let step_ns = max_park.as_nanos().min(u128::from(u64::MAX)) as u64;
                let target = if step_ns == 0 {
                    wake
                } else {
                    now.saturating_add(step_ns).min(wake)
                };
                self.idle_fast_forwards = self.idle_fast_forwards.saturating_add(1);
                self.machine.advance_idle(target);
                false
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

            if self.state == VmState::Running {
                self.maybe_emit_telemetry();
                if self.run_slice(&cmd_rx) {
                    break;
                }
            }
        }
    }
}

pub(crate) fn spawn_worker(
    id: VmId,
    machine: Box<dyn Machine>,
    display: Option<DisplayChannel>,
    audio: Option<AudioChannel>,
    trace: TraceChannel,
    options: VmOptions,
) -> (Sender<WorkerCommand>, Receiver<VmmEvent>, JoinHandle<()>) {
    let (cmd_tx, cmd_rx) = mpsc::channel();
    let (event_tx, event_rx) = mpsc::channel();
    let worker = VmWorker::new(id, machine, display, audio, trace, options, event_tx);
    let join = thread::Builder::new()
        .name(format!("rustyppc-{id}"))
        .spawn(move || worker.run(cmd_rx))
        .expect("failed to spawn VM worker thread");
    (cmd_tx, event_rx, join)
}
