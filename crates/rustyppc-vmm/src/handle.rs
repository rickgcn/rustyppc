//! Thread-safe handle for controlling a single running or paused VM instance.

use std::path::Path;
use std::sync::mpsc::{self, Sender};
use std::thread::JoinHandle;

use rustyppc_core::addr::EffAddr;
use rustyppc_core::irq::CpuId;
use rustyppc_debug::trace::{TraceChannel, TraceFilter};
use rustyppc_devices::input::HostInputEvent;
use rustyppc_devices::net::NetBackend;
use rustyppc_devices::storage::BlockBackend;
use rustyppc_devices::storage::atapi::ATAPI_SECTOR_SIZE;
use rustyppc_devices::storage::swim3::FLOPPY_SECTOR_SIZE;
use rustyppc_machine::catalog::machine::MachineId;
use rustyppc_machine::machine::StepOutcome;

use crate::audio::{AudioChannel, AudioConsumer};
use crate::display::{DisplayChannel, DisplayViewport};
use crate::error::VmmError;
use crate::protocol::{GdbFeedOutput, VmId, VmTelemetry};
use crate::snapshot::SnapshotBlob;
use crate::storage::RawFileBackend;
use crate::worker::WorkerCommand;

/// Control handle for one VM worker thread.
///
/// Dropping a [`VmHandle`] signals the worker thread to shut down cleanly and joins it so
/// no orphaned emulation threads remain.
pub struct VmHandle {
    id: VmId,
    machine_id: MachineId,
    display: Option<DisplayChannel>,
    audio: Option<AudioChannel>,
    trace: TraceChannel,
    cmd_tx: Option<Sender<WorkerCommand>>,
    join: Option<JoinHandle<()>>,
}

impl VmHandle {
    pub(crate) fn new(
        id: VmId,
        machine_id: MachineId,
        display: Option<DisplayChannel>,
        audio: Option<AudioChannel>,
        trace: TraceChannel,
        cmd_tx: Sender<WorkerCommand>,
        join: JoinHandle<()>,
    ) -> Self {
        Self {
            id,
            machine_id,
            display,
            audio,
            trace,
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

    /// Attaches a double-buffered frontend [`DisplayViewport`] to this VM's VMM-managed display
    /// channel, or returns `None` if the VM was created with an externally supplied `DisplaySink`.
    pub fn attach_display(&self) -> Option<DisplayViewport> {
        self.display.as_ref().map(DisplayChannel::attach_viewport)
    }

    /// Attaches a bounded stereo [`AudioConsumer`] to this VM's VMM-managed audio channel, or
    /// returns `None` if the VM was created with an externally supplied `AudioSink`.
    pub fn attach_audio(&self) -> Option<AudioConsumer> {
        self.audio.as_ref().map(AudioChannel::attach_consumer)
    }

    /// Returns a cloneable handle to this VM's streaming [`TraceChannel`].
    pub fn trace_channel(&self) -> TraceChannel {
        self.trace.clone()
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
        Ok(self.trace.dump_string())
    }

    pub fn set_trace_filter(&self, filter: TraceFilter) -> Result<(), VmmError> {
        self.trace.set_filter(filter);
        Ok(())
    }

    pub fn clear_trace(&self) {
        self.trace.clear();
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

    /// Enqueues a host keyboard or mouse event for delivery on the VM worker thread.
    ///
    /// Returns immediately without waiting for the worker slice so UI threads never block on
    /// emulation; when the worker is parked idle it wakes promptly to process the event.
    pub fn send_input(&self, event: HostInputEvent) -> Result<(), VmmError> {
        let tx = self.cmd_tx.as_ref().ok_or(VmmError::WorkerDisconnected)?;
        tx.send(WorkerCommand::Input(event))
            .map_err(|_| VmmError::WorkerDisconnected)
    }

    /// Exports the machine's current NVRAM contents, if the board provides battery-backed NVRAM.
    pub fn export_nvram(&self) -> Result<Option<Vec<u8>>, VmmError> {
        self.call_plain(WorkerCommand::ExportNvram)
    }

    /// Exports the machine's current PRAM contents, if the board provides battery-backed PRAM.
    pub fn export_pram(&self) -> Result<Option<Vec<u8>>, VmmError> {
        self.call_plain(WorkerCommand::ExportPram)
    }

    /// Inserts a removable [`BlockBackend`] into the named storage slot at a safe instruction boundary.
    pub fn insert_media(
        &self,
        slot_id: impl Into<String>,
        backend: Box<dyn BlockBackend>,
    ) -> Result<(), VmmError> {
        let slot_id = slot_id.into();
        self.call_result(|reply| WorkerCommand::InsertMedia {
            slot_id,
            backend,
            reply,
        })
    }

    /// Opens a read-only host optical disc image (`2048`-byte sectors) and inserts it into `slot_id`.
    pub fn insert_media_image(
        &self,
        slot_id: impl Into<String>,
        path: impl AsRef<Path>,
    ) -> Result<(), VmmError> {
        let backend = RawFileBackend::open(path, ATAPI_SECTOR_SIZE as u32, true)?;
        self.insert_media(slot_id, Box::new(backend))
    }

    /// Opens a raw floppy disk image (`512`-byte sectors) and inserts it into `slot_id`.
    pub fn insert_floppy_image(
        &self,
        slot_id: impl Into<String>,
        path: impl AsRef<Path>,
        read_only: bool,
    ) -> Result<(), VmmError> {
        let backend = RawFileBackend::open(path, FLOPPY_SECTOR_SIZE as u32, read_only)?;
        self.insert_media(slot_id, Box::new(backend))
    }

    /// Ejects removable media from the named storage slot at a safe instruction boundary.
    pub fn eject_media(&self, slot_id: impl Into<String>) -> Result<(), VmmError> {
        let slot_id = slot_id.into();
        self.call_result(|reply| WorkerCommand::EjectMedia { slot_id, reply })
    }

    /// Hot-swaps the Layer 2 [`NetBackend`] attached to the named NIC slot at a safe boundary.
    pub fn replace_net_backend(
        &self,
        slot_id: impl Into<String>,
        backend: Box<dyn NetBackend>,
    ) -> Result<(), VmmError> {
        let slot_id = slot_id.into();
        self.call_result(|reply| WorkerCommand::ReplaceNetBackend {
            slot_id,
            backend,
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
