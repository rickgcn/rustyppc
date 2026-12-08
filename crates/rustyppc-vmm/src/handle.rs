//! Thread-safe handle for controlling a single running or paused VM instance.

use std::sync::mpsc::{self, Sender};
use std::thread::JoinHandle;

use rustyppc_core::addr::EffAddr;
use rustyppc_core::irq::CpuId;
use rustyppc_debug::trace::TraceFilter;
use rustyppc_machine::catalog::machine::MachineId;
use rustyppc_machine::machine::StepOutcome;

use crate::error::VmmError;
use crate::protocol::{GdbFeedOutput, VmId, VmTelemetry};
use crate::snapshot::SnapshotBlob;
use crate::worker::WorkerCommand;

/// Control handle for one VM worker thread.
///
/// Dropping a [`VmHandle`] signals the worker thread to shut down cleanly and joins it so
/// no orphaned emulation threads remain.
pub struct VmHandle {
    id: VmId,
    machine_id: MachineId,
    cmd_tx: Option<Sender<WorkerCommand>>,
    join: Option<JoinHandle<()>>,
}

impl VmHandle {
    pub(crate) fn new(
        id: VmId,
        machine_id: MachineId,
        cmd_tx: Sender<WorkerCommand>,
        join: JoinHandle<()>,
    ) -> Self {
        Self {
            id,
            machine_id,
            cmd_tx: Some(cmd_tx),
            join: Some(join),
        }
    }

    pub fn id(&self) -> VmId {
        self.id
    }

    pub fn machine_id(&self) -> MachineId {
        self.machine_id
    }

    pub fn start(&self) -> Result<(), VmmError> {
        self.call_result(WorkerCommand::Start)
    }

    pub fn pause(&self) -> Result<(), VmmError> {
        self.call_result(WorkerCommand::Pause)
    }

    pub fn resume(&self) -> Result<(), VmmError> {
        self.call_result(WorkerCommand::Resume)
    }

    pub fn step_one(&self) -> Result<StepOutcome, VmmError> {
        self.call_result(WorkerCommand::StepOne)
    }

    pub fn reset(&self, hard: bool) -> Result<(), VmmError> {
        self.call_result(|reply| WorkerCommand::Reset { hard, reply })
    }

    pub fn power_off(&self) -> Result<(), VmmError> {
        self.call_result(WorkerCommand::PowerOff)
    }

    pub fn save_snapshot(&self) -> Result<SnapshotBlob, VmmError> {
        self.call_result(WorkerCommand::SaveSnapshot)
    }

    pub fn restore_snapshot(&self, blob: SnapshotBlob) -> Result<(), VmmError> {
        self.call_result(|reply| WorkerCommand::RestoreSnapshot { blob, reply })
    }

    pub fn telemetry(&self) -> Result<VmTelemetry, VmmError> {
        self.call_plain(WorkerCommand::Telemetry)
    }

    pub fn dump_trace(&self) -> Result<String, VmmError> {
        self.call_plain(WorkerCommand::DumpTrace)
    }

    pub fn set_trace_filter(&self, filter: TraceFilter) -> Result<(), VmmError> {
        self.call_plain(|reply| WorkerCommand::SetTraceFilter { filter, reply })
    }

    pub fn add_exec_breakpoint(&self, addr: EffAddr, cpu: Option<CpuId>) -> Result<bool, VmmError> {
        self.call_plain(|reply| WorkerCommand::AddExecBreakpoint { addr, cpu, reply })
    }

    pub fn remove_exec_breakpoint(
        &self,
        addr: EffAddr,
        cpu: Option<CpuId>,
    ) -> Result<bool, VmmError> {
        self.call_plain(|reply| WorkerCommand::RemoveExecBreakpoint { addr, cpu, reply })
    }

    /// Feeds raw GDB RSP bytes into this VM's per-instance [`rustyppc_debug::gdb::GdbSession`]
    /// at a safe instruction boundary and returns outgoing reply bytes.
    pub fn gdb_feed(&self, bytes: &[u8]) -> Result<GdbFeedOutput, VmmError> {
        let owned = bytes.to_vec();
        self.call_result(|reply| WorkerCommand::GdbFeed {
            bytes: owned,
            reply,
        })
    }

    /// Stops and joins the underlying VM worker thread idempotently.
    pub fn shutdown(&mut self) {
        if let Some(tx) = self.cmd_tx.take() {
            let (reply_tx, reply_rx) = mpsc::sync_channel(1);
            let _ = tx.send(WorkerCommand::Shutdown(reply_tx));
            let _ = reply_rx.recv();
        }
        if let Some(handle) = self.join.take() {
            let _ = handle.join();
        }
    }

    fn call_result<T>(
        &self,
        build: impl FnOnce(mpsc::SyncSender<Result<T, VmmError>>) -> WorkerCommand,
    ) -> Result<T, VmmError> {
        let tx = self.cmd_tx.as_ref().ok_or(VmmError::WorkerDisconnected)?;
        let (reply_tx, reply_rx) = mpsc::sync_channel(1);
        tx.send(build(reply_tx))
            .map_err(|_| VmmError::WorkerDisconnected)?;
        reply_rx.recv().map_err(|_| VmmError::WorkerDisconnected)?
    }

    fn call_plain<T>(
        &self,
        build: impl FnOnce(mpsc::SyncSender<T>) -> WorkerCommand,
    ) -> Result<T, VmmError> {
        let tx = self.cmd_tx.as_ref().ok_or(VmmError::WorkerDisconnected)?;
        let (reply_tx, reply_rx) = mpsc::sync_channel(1);
        tx.send(build(reply_tx))
            .map_err(|_| VmmError::WorkerDisconnected)?;
        reply_rx.recv().map_err(|_| VmmError::WorkerDisconnected)
    }
}

impl Drop for VmHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}
