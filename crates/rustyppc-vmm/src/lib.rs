//! Hypervisor control plane, VM lifecycle management, and binary snapshot framing for `RustyPPC`.
//!
//! All VM orchestration is board-agnostic and instance-owned with zero global state.

pub mod audio;
pub mod display;
pub mod error;
pub mod handle;
pub mod manager;
pub mod net;
pub mod protocol;
pub mod rtc;
pub mod snapshot;
pub mod state;
pub mod storage;
pub(crate) mod worker;
