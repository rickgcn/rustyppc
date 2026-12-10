//! Host network transport ports and Ethernet controller models.
//!
//! All network interface controllers in `rustyppc-devices` exchange standard Layer 2 Ethernet
//! frames (without the trailing 4-byte hardware FCS) through the narrow [`NetBackend`] trait so
//! switch fabrics, NAT routers, and capture taps live cleanly in upper layers.

pub mod bmac;

use std::sync::Arc;
use std::sync::atomic::AtomicBool;

/// Host-side Layer 2 Ethernet transport attached to an emulated network controller.
///
/// Frames passed across this boundary contain the 14-byte Ethernet header and payload (without
/// the 4-byte IEEE 802.3 FCS). Individual NIC models are responsible for padding, FCS generation
/// or stripping, address filtering, and hardware-specific status trailers.
pub trait NetBackend: Send {
    /// Transmits a complete Layer 2 Ethernet frame from the guest NIC onto the attached fabric.
    fn send_frame(&mut self, frame: &[u8]);

    /// Pops the next incoming Layer 2 Ethernet frame queued for this NIC, if any.
    fn try_recv_frame(&mut self) -> Option<Vec<u8>>;

    /// Reports whether the virtual cable/port currently has carrier link.
    fn link_up(&self) -> bool {
        true
    }

    /// Installs an atomic wake flag that the backend sets whenever a new inbound frame arrives.
    fn set_rx_notify(&mut self, _notify: Arc<AtomicBool>) {}
}

/// Disconnected network cable stub (link down, transmits dropped, never delivers frames).
#[derive(Debug, Default)]
pub struct NullNet;

impl NetBackend for NullNet {
    fn send_frame(&mut self, _frame: &[u8]) {}

    fn try_recv_frame(&mut self) -> Option<Vec<u8>> {
        None
    }

    fn link_up(&self) -> bool {
        false
    }
}
