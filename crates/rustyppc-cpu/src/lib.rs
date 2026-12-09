//! Multi-model `PowerPC` processor cores for `RustyPPC`.
//!
//! 32-bit `PowerPC` implementations share [`ppc`], with chip-specific profiles and
//! SPR definitions isolated in per-model submodules (starting with [`ppc::mpc750`]).
//! Future 64-bit cores will live in a sibling `ppc64` module under [`cpu::Cpu`].

pub mod cpu;
pub mod inspect;
pub mod ppc;
pub mod softfloat;
