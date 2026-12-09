//! Serial controller chip models and host backend port (`Zilog Z85C30 ESCC`).

pub mod z8530;

use std::sync::Arc;
use std::sync::atomic::AtomicBool;

/// Host-side character stream attached to a guest serial channel.
pub trait SerialBackend: Send {
    /// Consumes one transmitted byte emitted by the guest serial transmitter.
    fn write_tx(&mut self, byte: u8);

    /// Pops the next received byte from the host input stream, if available.
    fn read_rx(&mut self) -> Option<u8>;

    /// Returns `true` if at least one host input byte is waiting to be read.
    fn has_rx(&self) -> bool;

    /// Registers an optional lock-free notification flag set whenever new host RX bytes arrive.
    fn set_rx_notify(&mut self, _flag: Arc<AtomicBool>) {}
}

/// Sink-only serial backend representing an unconnected serial port.
#[derive(Debug, Default)]
pub struct NullSerial;

impl SerialBackend for NullSerial {
    fn write_tx(&mut self, _byte: u8) {}

    fn read_rx(&mut self) -> Option<u8> {
        None
    }

    fn has_rx(&self) -> bool {
        false
    }
}
