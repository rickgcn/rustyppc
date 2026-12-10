//! Reusable hardware chip models and bus protocols for `RustyPPC`.
//!
//! Devices depend strictly on `rustyppc-core` with zero machine-specific wiring or UI metadata,
//! aggregating sub-components along real hardware bus hierarchies.

pub mod adb;
pub mod audio;
pub mod bridge;
pub mod dma;
pub mod i2c;
pub mod input;
pub mod irq;
pub mod macio;
pub mod net;
pub mod pci;
pub mod pmu;
pub mod serial;
pub mod storage;
pub mod video;
