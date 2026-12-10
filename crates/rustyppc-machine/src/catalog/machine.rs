//! Machine board metadata descriptors and per-instance [`MachineCatalog`].

use std::collections::BTreeMap;
use std::fmt;

use rustyppc_core::time::ClockDomain;

use crate::catalog::device::{BusKind, DeviceCategory};

/// Stable identifier for a registered machine board (for example `"apple.gossamer-rev-bc"`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct MachineId(pub &'static str);

impl fmt::Display for MachineId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.0)
    }
}

/// Firmware architecture family used to group compatible ROM layouts and platform conventions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MachineFamily {
    OldWorld,
    NewWorld,
}

/// One board-supported CPU core clock speed option.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CpuClockOption {
    pub mhz: u32,
    pub label: &'static str,
    pub clock: ClockDomain,
}

/// Allowed CPU models, clock speeds, core count bounds, and default bus/timebase clock domains.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CpuTopology {
    pub allowed_models: &'static [&'static str],
    /// Permitted CPU core clock options; an empty slice uses the board's built-in default clock.
    pub allowed_clocks: &'static [CpuClockOption],
    pub default_clock_mhz: u32,
    pub min_cpus: u16,
    pub max_cpus: u16,
    pub default_bus_clock: ClockDomain,
    pub default_timebase_clock: ClockDomain,
}

impl CpuTopology {
    /// Looks up a supported clock option by nominal megahertz.
    pub fn find_clock(&self, mhz: u32) -> Option<&'static CpuClockOption> {
        self.allowed_clocks.iter().find(|opt| opt.mhz == mhz)
    }
}

/// Physical RAM DIMM slot constraints for a board.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MemoryTopology {
    pub dimm_slots: usize,
    /// Valid per-DIMM sizes in MiB (include `0` if empty slots are permitted).
    pub allowed_dimm_mib: &'static [u32],
    pub min_total_mib: u32,
    pub max_total_mib: u32,
}

/// Firmware ROM image requirements for a board.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RomSpec {
    pub label: &'static str,
    /// Permitted ROM image sizes in bytes.
    pub allowed_sizes: &'static [usize],
    pub required: bool,
}

/// Declarative definition of one expansion, storage, or onboard configurable slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlotDescriptor {
    pub id: &'static str,
    pub label: &'static str,
    pub bus: BusKind,
    /// Permitted device categories; an empty slice accepts any category on [`Self::bus`].
    pub allowed_categories: &'static [DeviceCategory],
    pub required: bool,
}

/// Full declarative hardware blueprint for a machine board.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MachineDescriptor {
    pub id: MachineId,
    pub name: &'static str,
    pub year: u16,
    pub family: MachineFamily,
    pub cpu: CpuTopology,
    pub memory: MemoryTopology,
    pub rom: RomSpec,
    pub slots: &'static [SlotDescriptor],
}

impl MachineDescriptor {
    pub fn find_slot(&self, slot_id: &str) -> Option<&'static SlotDescriptor> {
        self.slots.iter().find(|s| s.id == slot_id)
    }
}

/// Instance-owned registry of available machine board descriptors.
#[derive(Debug, Default, Clone)]
pub struct MachineCatalog {
    entries: BTreeMap<&'static str, &'static MachineDescriptor>,
}

impl MachineCatalog {
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers `desc`, returning `false` without overwriting if its [`MachineId`] already exists.
    pub fn register(&mut self, desc: &'static MachineDescriptor) -> bool {
        if self.entries.contains_key(desc.id.0) {
            return false;
        }
        self.entries.insert(desc.id.0, desc);
        true
    }

    pub fn get(&self, id: &str) -> Option<&'static MachineDescriptor> {
        self.entries.get(id).copied()
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Iterates over all registered machines in deterministic [`MachineId`] order.
    pub fn iter(&self) -> impl Iterator<Item = &'static MachineDescriptor> + '_ {
        self.entries.values().copied()
    }
}
