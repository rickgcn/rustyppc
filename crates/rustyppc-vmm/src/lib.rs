//! Hypervisor control plane, VM lifecycle management, and binary snapshot framing for `RustyPPC`.
//!
//! All VM orchestration is board-agnostic and instance-owned with zero global state.

pub mod error;
pub mod snapshot;
pub mod state;
