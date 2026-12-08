//! Lock-free power and reset signaling line shared between system-management devices
//! (such as Cuda or PMU) and the VMM execution loop.

use std::sync::atomic::{AtomicU8, Ordering};

use rustyppc_devices::pmu::{PowerSignal, PowerSink};

const BIT_SOFT_RESET: u8 = 1 << 0;
const BIT_HARD_RESET: u8 = 1 << 1;
const BIT_POWER_OFF: u8 = 1 << 2;

/// Power or reset transition requested by guest hardware or host control commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PowerRequest {
    /// Assert `SRESET` on the processor without clearing software-retained state.
    SoftReset,
    /// Full hardware reset of all processors and board devices.
    HardReset,
    /// Power off the machine cleanly.
    PowerOff,
}

/// Thread-safe power/reset signal latch polled by the VMM at instruction boundaries.
#[derive(Debug, Default)]
pub struct PowerControl {
    pending: AtomicU8,
}

impl PowerControl {
    pub const fn new() -> Self {
        Self {
            pending: AtomicU8::new(0),
        }
    }

    pub fn request(&self, req: PowerRequest) {
        let bit = match req {
            PowerRequest::SoftReset => BIT_SOFT_RESET,
            PowerRequest::HardReset => BIT_HARD_RESET,
            PowerRequest::PowerOff => BIT_POWER_OFF,
        };
        self.pending.fetch_or(bit, Ordering::AcqRel);
    }

    pub fn has_pending(&self) -> bool {
        self.pending.load(Ordering::Acquire) != 0
    }

    /// Returns the highest-priority pending request (`PowerOff > HardReset > SoftReset`).
    pub fn peek(&self) -> Option<PowerRequest> {
        decode_highest(self.pending.load(Ordering::Acquire))
    }

    /// Atomically clears all pending bits and returns the highest-priority request.
    pub fn take(&self) -> Option<PowerRequest> {
        decode_highest(self.pending.swap(0, Ordering::AcqRel))
    }

    pub fn clear(&self) {
        self.pending.store(0, Ordering::Release);
    }
}

impl PowerSink for PowerControl {
    fn request(&self, signal: PowerSignal) {
        let req = match signal {
            PowerSignal::SoftReset => PowerRequest::SoftReset,
            PowerSignal::HardReset => PowerRequest::HardReset,
            PowerSignal::PowerOff => PowerRequest::PowerOff,
        };
        PowerControl::request(self, req);
    }
}

const fn decode_highest(bits: u8) -> Option<PowerRequest> {
    if (bits & BIT_POWER_OFF) != 0 {
        Some(PowerRequest::PowerOff)
    } else if (bits & BIT_HARD_RESET) != 0 {
        Some(PowerRequest::HardReset)
    } else if (bits & BIT_SOFT_RESET) != 0 {
        Some(PowerRequest::SoftReset)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn priority_orders_power_off_over_hard_and_soft_reset() {
        let ctrl = PowerControl::new();
        assert!(!ctrl.has_pending());
        assert_eq!(ctrl.take(), None);

        ctrl.request(PowerRequest::SoftReset);
        assert_eq!(ctrl.peek(), Some(PowerRequest::SoftReset));

        ctrl.request(PowerRequest::HardReset);
        assert_eq!(ctrl.peek(), Some(PowerRequest::HardReset));

        ctrl.request(PowerRequest::PowerOff);
        assert_eq!(ctrl.peek(), Some(PowerRequest::PowerOff));

        assert_eq!(ctrl.take(), Some(PowerRequest::PowerOff));
        assert!(!ctrl.has_pending());
        assert_eq!(ctrl.take(), None);
    }
}
