//! System-management microcontrollers and VIA peripheral interfaces (`W65C22`, `APPLE-VIA`,
//! `G3DEVNOTE §2`).

pub mod cuda;
pub mod via6522;

/// Power or reset signal asserted by a system-management controller (such as Cuda or PMU).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PowerSignal {
    /// Assert processor soft reset without clearing software-retained state.
    SoftReset,
    /// Full hardware reset of the platform.
    HardReset,
    /// Remove system power cleanly.
    PowerOff,
}

/// Board-provided sink that receives power and reset requests from system-management devices.
pub trait PowerSink: Send + Sync {
    /// Latches `signal` for handling at the next board execution boundary.
    fn request(&self, signal: PowerSignal);
}
