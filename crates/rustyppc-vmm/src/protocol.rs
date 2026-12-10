//! Public control-plane identifiers, options, telemetry, and asynchronous events.

use std::fmt;
use std::time::Duration;

use rustyppc_core::addr::EffAddr;
use rustyppc_core::irq::CpuId;
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{TraceFilter, TraceLevel};

use crate::state::VmState;

/// Unique identifier for a VM instance owned by a [`crate::manager::Vmm`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct VmId(pub u64);

impl fmt::Display for VmId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "vm-{}", self.0)
    }
}

/// Strategy used by a VM worker thread when all CPU cores report [`rustyppc_cpu::cpu::StepStatus::Idle`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IdlePolicy {
    /// Immediately fast-forward virtual time to the next scheduled wakeup (ideal for tests).
    InstantFastForward,
    /// Park on the command channel for up to `min(next_wakeup - now, max_park)` before advancing.
    RealtimePark { max_park: Duration },
}

/// Per-VM runtime configuration supplied to [`crate::manager::Vmm::create_vm`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VmOptions {
    pub idle_policy: IdlePolicy,
    pub trace_capacity: usize,
    pub trace_filter: TraceFilter,
    /// Maximum architectural steps executed per worker slice before polling control commands.
    pub run_quantum: u32,
    /// Optional wall-clock interval for pushing periodic [`VmmEvent::Telemetry`] updates.
    pub telemetry_interval: Option<Duration>,
}

impl Default for VmOptions {
    fn default() -> Self {
        Self {
            idle_policy: IdlePolicy::RealtimePark {
                max_park: Duration::from_millis(5),
            },
            trace_capacity: 4096,
            trace_filter: TraceFilter::all(TraceLevel::Info),
            run_quantum: 4096,
            telemetry_interval: None,
        }
    }
}

/// Lightweight telemetry snapshot queried from a VM instance or pushed via [`VmmEvent::Telemetry`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VmTelemetry {
    pub state: VmState,
    pub virtual_time: VirtTime,
    pub retired_steps: u64,
    pub total_cycles: u64,
    pub idle_fast_forwards: u64,
    /// Cumulative number of frames submitted by the guest video controller.
    pub presented_frames: u64,
    /// Active guest display resolution `(width, height)`, if a frame has been presented.
    pub display_resolution: Option<(u32, u32)>,
    /// Guest frame rate scaled by 10 (for example `598` represents `59.8 FPS`).
    pub guest_fps_x10: u32,
    /// Virtual clock speed as a percentage of wall-clock real time (`100` = real-time).
    pub speed_percent: u32,
    /// Execution throughput in MIPS scaled by 10 (for example `185` represents `18.5 MIPS`).
    pub mips_x10: u32,
    /// Cumulative completed storage I/O operations across attached block controllers.
    pub storage_io_ops: u64,
    /// Cumulative completed hard disk I/O operations (ATA and SCSI disks).
    pub hdd_io_ops: u64,
    /// Cumulative completed optical drive I/O operations (ATAPI and SCSI CD-ROMs).
    pub cd_io_ops: u64,
    /// Cumulative completed floppy drive I/O operations.
    pub fdd_io_ops: u64,
    /// Cumulative Ethernet frames transmitted or received across attached NICs.
    pub net_io_ops: u64,
}

/// Result returned by [`crate::handle::VmHandle::gdb_feed`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GdbFeedOutput {
    /// Raw RSP response bytes to write back to the remote GDB client.
    pub outgoing: Vec<u8>,
    /// VM lifecycle state after processing the incoming GDB bytes.
    pub state: VmState,
}

/// Asynchronous lifecycle and diagnostic events emitted by a VM worker thread.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VmmEvent {
    StateChanged {
        vm_id: VmId,
        from: VmState,
        to: VmState,
    },
    BreakpointHit {
        vm_id: VmId,
        cpu: CpuId,
        pc: EffAddr,
    },
    PowerOff {
        vm_id: VmId,
    },
    /// Asynchronous GDB RSP bytes (such as stop replies after `continue`) to forward to the client.
    GdbOutput {
        vm_id: VmId,
        bytes: Vec<u8>,
    },
    /// Periodic status-bar telemetry update emitted when [`VmOptions::telemetry_interval`] is set.
    Telemetry {
        vm_id: VmId,
        telemetry: VmTelemetry,
    },
    /// Guest software ejected removable media from a storage slot (such as an ATAPI CD-ROM).
    MediaEjected {
        vm_id: VmId,
        slot_id: String,
    },
    Faulted {
        vm_id: VmId,
        cpu: CpuId,
        reason: String,
        trace_dump: String,
    },
}
