//! Multi-model `PowerPC` processor cores for `RustyPPC`.
//!
//! 32-bit `PowerPC` implementations share [`ppc`], with chip-specific profiles and
//! SPR definitions isolated in per-model submodules (starting with [`ppc::mpc750`]).

pub mod ppc;
