//! Declarative virtual machine configuration data types (`MachineSpec`).
//!
//! Kept as dependency-free plain Rust structures so configuration validation and board
//! assembly stay decoupled from any specific file format (such as TOML or JSON).

use std::collections::BTreeMap;

use crate::catalog::device::ParamValue;

/// Current configuration schema version accepted by [`crate::validate::validate_spec`].
pub const CURRENT_SCHEMA_VERSION: u32 = 1;

/// Execution backend selected for guest CPU instruction dispatch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CpuEngine {
    /// Cranelift block JIT compiler with interpreter fallback for cold/privileged ops.
    #[default]
    Jit,
    /// Pure reference interpreter (bit-exact verification baseline).
    Interpreter,
}

impl CpuEngine {
    /// Returns the canonical lowercase string identifier (`"jit"` or `"interpreter"`).
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Jit => "jit",
            Self::Interpreter => "interpreter",
        }
    }

    /// Parses `"jit"` or `"interpreter"` (case-insensitive).
    pub fn parse(raw: &str) -> Option<Self> {
        if raw.eq_ignore_ascii_case("jit") {
            Some(Self::Jit)
        } else if raw.eq_ignore_ascii_case("interpreter") {
            Some(Self::Interpreter)
        } else {
            None
        }
    }
}

/// Binding of a registered device and its parameters to a named board slot.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SlotAttachment {
    pub slot_id: String,
    pub device_id: String,
    pub params: BTreeMap<String, ParamValue>,
}

impl SlotAttachment {
    pub fn new(slot_id: impl Into<String>, device_id: impl Into<String>) -> Self {
        Self {
            slot_id: slot_id.into(),
            device_id: device_id.into(),
            params: BTreeMap::new(),
        }
    }

    pub fn with_param(mut self, key: impl Into<String>, value: ParamValue) -> Self {
        self.params.insert(key.into(), value);
        self
    }
}

/// Complete declarative hardware configuration for one VM instance.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MachineSpec {
    pub schema_version: u32,
    pub machine_id: String,
    pub cpu_model: String,
    /// Optional nominal CPU clock in MHz (`None` selects the board's default speed).
    pub cpu_clock_mhz: Option<u32>,
    /// Execution backend for guest CPU cores (defaults to [`CpuEngine::Jit`]).
    pub cpu_engine: CpuEngine,
    pub cpu_count: u16,
    /// Per-DIMM RAM capacities in MiB (`0` represents an unpopulated DIMM slot).
    pub dimm_mib: Vec<u32>,
    /// Size in bytes of the configured firmware ROM image, if provided.
    pub rom_size_bytes: Option<usize>,
    pub slots: Vec<SlotAttachment>,
}

impl MachineSpec {
    pub fn new(machine_id: impl Into<String>, cpu_model: impl Into<String>) -> Self {
        Self {
            schema_version: CURRENT_SCHEMA_VERSION,
            machine_id: machine_id.into(),
            cpu_model: cpu_model.into(),
            cpu_clock_mhz: None,
            cpu_engine: CpuEngine::default(),
            cpu_count: 1,
            dimm_mib: Vec::new(),
            rom_size_bytes: None,
            slots: Vec::new(),
        }
    }

    /// Returns the saturated sum of all configured DIMM capacities in MiB.
    pub fn total_memory_mib(&self) -> u32 {
        self.dimm_mib
            .iter()
            .copied()
            .fold(0u32, u32::saturating_add)
    }
}
