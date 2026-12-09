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
}

impl Default for VmOptions {
    fn default() -> Self {
        Self {
            idle_policy: IdlePolicy::RealtimePark {
                max_park: Duration::from_millis(5),
            },
            trace_capacity: 4096,
            trace_filter: TraceFilter::all(TraceLevel::Info),
            run_quantum: 1024,
        }
    }
}

/// Lightweight telemetry snapshot queried from a VM instance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VmTelemetry {
    pub state: VmState,
    pub virtual_time: VirtTime,
    pub retired_steps: u64,
    pub total_cycles: u64,
    pub idle_fast_forwards: u64,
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
    Faulted {
        vm_id: VmId,
        cpu: CpuId,
        reason: String,
        trace_dump: String,
    },
}
