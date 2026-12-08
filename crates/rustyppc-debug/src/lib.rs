//! Per-VM diagnostic and debugging facilities for `RustyPPC`.
//!
//! All debug state (structured trace ring buffers, execution breakpoints, watchpoints,
//! and future remote protocol sessions) is instance-owned with zero global mutable state,
//! allowing concurrent multi-VM isolation and side-effect-free inspection.

pub mod breakpoint;
pub mod gdb;
pub mod inspect;
pub mod trace;
