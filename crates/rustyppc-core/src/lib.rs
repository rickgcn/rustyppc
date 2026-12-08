//! Foundational hardware-emulation primitives for `RustyPPC`.
//!
//! Contains only bus-agnostic value types and core traits shared across CPU,
//! device, machine, and VMM crates: address/range types, byte-order helpers,
//! physical bus and DMA contracts, interrupt routing abstractions, drift-free
//! virtual time math, and object-safe state snapshot contracts.
//!
//! Concrete bus protocols (PCI, AGP, ADB), runtime routers, backing memory,
//! event schedulers, and device catalogs intentionally live in higher crates.

pub mod addr;
pub mod bus;
pub mod endian;
pub mod irq;
pub mod snapshot;
pub mod time;
