//! Unified error types returned by the `rustyppc-vmm` control plane.

use std::error::Error;
use std::fmt;

use rustyppc_core::snapshot::SnapshotError;
use rustyppc_machine::machine::BuildError;

use crate::state::VmState;
use crate::storage::StorageError;

/// Structured error returned by VMM lifecycle, catalog, snapshot, and worker operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VmmError {
    /// Failed to validate a `MachineSpec` or construct the requested board.
    Build(BuildError),
    /// Requested lifecycle action is not permitted in the VM's current state.
    InvalidTransition { from: VmState, action: &'static str },
    /// Underlying `Snapshotable` encode/decode error.
    Snapshot(SnapshotError),
    /// Snapshot wire header or framing failed structural validation.
    CorruptSnapshot(&'static str),
    /// Snapshot header declares feature flags unsupported by this build.
    UnsupportedSnapshotFlags { flags: u32 },
    /// Snapshot CRC32 checksum failed verification.
    SnapshotChecksumMismatch { expected: u32, found: u32 },
    /// Snapshot belongs to a different machine board than the restore target.
    MachineMismatch { expected: String, found: String },
    /// Snapshot root component identifier did not match the target machine.
    RootIdMismatch { expected: String, found: String },
    /// Referenced VM instance ID does not exist in this `Vmm` manager.
    VmNotFound(u64),
    /// Host storage image open, lock, creation, or runtime media hot-swap failed.
    Storage(String),
    /// Virtual switch or guest network attachment operation failed.
    Network(String),
    /// Target VM worker thread has already exited.
    WorkerDisconnected,
}

impl fmt::Display for VmmError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Build(err) => write!(f, "{err}"),
            Self::InvalidTransition { from, action } => {
                write!(f, "cannot perform '{action}' while VM is in state {from}")
            }
            Self::Snapshot(err) => write!(f, "snapshot error: {err}"),
            Self::CorruptSnapshot(reason) => write!(f, "corrupt snapshot: {reason}"),
            Self::UnsupportedSnapshotFlags { flags } => {
                write!(f, "unsupported snapshot flags {flags:#010X}")
            }
            Self::SnapshotChecksumMismatch { expected, found } => write!(
                f,
                "snapshot checksum mismatch: expected {expected:#010X}, found {found:#010X}"
            ),
            Self::MachineMismatch { expected, found } => write!(
                f,
                "snapshot machine mismatch: target is '{expected}', snapshot is '{found}'"
            ),
            Self::RootIdMismatch { expected, found } => write!(
                f,
                "snapshot root id mismatch: target is '{expected}', snapshot is '{found}'"
            ),
            Self::VmNotFound(id) => write!(f, "VM instance {id} not found"),
            Self::Storage(reason) => write!(f, "storage error: {reason}"),
            Self::Network(reason) => write!(f, "network error: {reason}"),
            Self::WorkerDisconnected => f.write_str("VM worker thread disconnected"),
        }
    }
}

impl Error for VmmError {}

impl From<BuildError> for VmmError {
    fn from(value: BuildError) -> Self {
        Self::Build(value)
    }
}

impl From<SnapshotError> for VmmError {
    fn from(value: SnapshotError) -> Self {
        Self::Snapshot(value)
    }
}

impl From<StorageError> for VmmError {
    fn from(value: StorageError) -> Self {
        Self::Storage(value.to_string())
    }
}
