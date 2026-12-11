//! Cranelift block JIT compiler and execution engine for 32-bit `PowerPC` cores.
//!
//! Compiles guest basic blocks keyed by physical address and translation-affecting `MSR` flags,
//! inlining hot integer, branch, and software-TLB RAM fast paths while delegating privileged,
//! MMIO, soft-float, and self-modifying-code edge cases back to the reference interpreter in
//! [`rustyppc_cpu`] so architectural state and cycle accounting stay bit-exact.
pub mod arena;
pub mod cache;
pub mod compiler;
pub mod context;
pub mod engine;
pub mod helpers;
