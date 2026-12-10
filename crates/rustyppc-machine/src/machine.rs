//! Executable board contract ([`Machine`]) and metadata-coupled [`MachineFactory`].
//!
//! `rustyppc-vmm` interacts exclusively through these traits so adding new boards or CPU
//! families never requires machine-specific branches in the control plane.

use std::collections::BTreeMap;
use std::error::Error;
use std::fmt;
use std::sync::Arc;

use rustyppc_core::irq::CpuId;
use rustyppc_core::snapshot::Snapshotable;
use rustyppc_core::time::VirtTime;
use rustyppc_cpu::cpu::{Cpu, StepStatus};
use rustyppc_debug::trace::TraceSink;
use rustyppc_devices::audio::AudioSink;
use rustyppc_devices::input::HostInputEvent;
use rustyppc_devices::net::NetBackend;
use rustyppc_devices::pci::PciDevice;
use rustyppc_devices::serial::SerialBackend;
use rustyppc_devices::storage::BlockBackend;
use rustyppc_devices::video::DisplaySink;

use crate::catalog::device::DeviceCatalog;
use crate::catalog::machine::{MachineCatalog, MachineDescriptor, MachineId};
use crate::runtime::address_space::AddressSpace;
use crate::runtime::power::PowerRequest;
use crate::spec::MachineSpec;
use crate::validate::{ValidationError, validate_spec};

/// Outcome of executing one architectural step on a [`Machine`].
///
/// Reuses [`StepStatus`] directly while surfacing any board-level [`PowerRequest`] triggered
/// during the same step without losing retired cycle accounting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StepOutcome {
    pub cpu: CpuId,
    pub status: StepStatus,
    pub power: Option<PowerRequest>,
}

/// Summary of executing up to `max_steps` architectural steps in a single [`Machine::step_batch`] call.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BatchOutcome {
    pub cpu: CpuId,
    pub steps_retired: u32,
    pub cycles_retired: u64,
    pub last_status: StepStatus,
    pub power: Option<PowerRequest>,
}

/// External host-supplied resources passed into [`MachineBuilder::build`] alongside [`MachineSpec`].
#[derive(Default)]
pub struct BuildResources {
    pub rom: Option<Arc<[u8]>>,
    pub nvram: Option<Vec<u8>>,
    pub pram: Option<Vec<u8>>,
    pub initial_rtc_mac_secs: Option<u32>,
    /// Indexed host serial backends (`0` = primary port, `1` = secondary port).
    pub serial_ports: BTreeMap<usize, Box<dyn SerialBackend>>,
    /// Block storage backends keyed by board slot identifier (for example `"ide0-master"`).
    pub block_backends: BTreeMap<String, Box<dyn BlockBackend>>,
    /// Optional host display consumer for the board's primary video controller.
    pub display: Option<Arc<dyn DisplaySink>>,
    /// Optional host audio consumer for the board's primary sound controller.
    pub audio: Option<Arc<dyn AudioSink>>,
    /// Host Layer 2 network backends keyed by board NIC slot identifier (for example `"ethernet0"`).
    pub net_backends: BTreeMap<String, Box<dyn NetBackend>>,
    /// Factory station MAC addresses keyed by board NIC slot identifier.
    pub net_mac_addresses: BTreeMap<String, [u8; 6]>,
    /// Pre-built expansion PCI devices keyed by board slot identifier (for example `"pci-slot-a"`).
    pub pci_devices: BTreeMap<String, Box<dyn PciDevice>>,
    /// Optional per-VM hardware trace sink shared across CPUs, buses, and devices.
    pub trace: Option<Arc<dyn TraceSink>>,
}

impl BuildResources {
    pub fn with_rom(rom: Arc<[u8]>) -> Self {
        Self {
            rom: Some(rom),
            ..Self::default()
        }
    }

    pub fn with_nvram(mut self, nvram: Vec<u8>) -> Self {
        self.nvram = Some(nvram);
        self
    }

    pub fn with_pram(mut self, pram: Vec<u8>) -> Self {
        self.pram = Some(pram);
        self
    }

    pub fn with_rtc(mut self, initial_rtc_mac_secs: u32) -> Self {
        self.initial_rtc_mac_secs = Some(initial_rtc_mac_secs);
        self
    }

    pub fn with_serial(mut self, port_index: usize, backend: Box<dyn SerialBackend>) -> Self {
        self.serial_ports.insert(port_index, backend);
        self
    }

    pub fn with_block_backend(
        mut self,
        slot_id: impl Into<String>,
        backend: Box<dyn BlockBackend>,
    ) -> Self {
        self.block_backends.insert(slot_id.into(), backend);
        self
    }

    pub fn with_display(mut self, display: Arc<dyn DisplaySink>) -> Self {
        self.display = Some(display);
        self
    }

    pub fn with_audio(mut self, audio: Arc<dyn AudioSink>) -> Self {
        self.audio = Some(audio);
        self
    }

    pub fn with_net_backend(
        mut self,
        slot_id: impl Into<String>,
        backend: Box<dyn NetBackend>,
    ) -> Self {
        self.net_backends.insert(slot_id.into(), backend);
        self
    }

    pub fn with_net_mac(mut self, slot_id: impl Into<String>, mac: [u8; 6]) -> Self {
        self.net_mac_addresses.insert(slot_id.into(), mac);
        self
    }

    pub fn with_pci_device(
        mut self,
        slot_id: impl Into<String>,
        device: Box<dyn PciDevice>,
    ) -> Self {
        self.pci_devices.insert(slot_id.into(), device);
        self
    }

    pub fn with_trace(mut self, trace: Arc<dyn TraceSink>) -> Self {
        self.trace = Some(trace);
        self
    }
}

/// Failure returned when validating a [`MachineSpec`] or assembling a [`Machine`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BuildError {
    Validation(Vec<ValidationError>),
    UnsupportedMachine(String),
    MissingResource(&'static str),
    InvalidResource(String),
}

impl fmt::Display for BuildError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Validation(errs) => {
                write!(
                    f,
                    "machine specification failed validation ({} error(s))",
                    errs.len()
                )
            }
            Self::UnsupportedMachine(id) => write!(f, "no builder registered for machine '{id}'"),
            Self::MissingResource(name) => write!(f, "missing required host resource '{name}'"),
            Self::InvalidResource(reason) => write!(f, "invalid host resource: {reason}"),
        }
    }
}

impl Error for BuildError {}

/// Uniform execution interface implemented by every concrete machine board.
pub trait Machine: Snapshotable + Send {
    fn machine_id(&self) -> MachineId;

    /// Current virtual simulation clock of the board.
    fn now(&self) -> VirtTime;

    /// Earliest upcoming virtual timestamp at which a timer or decrementer can wake an idle core.
    fn next_wakeup(&self) -> Option<VirtTime>;

    fn cpu_ids(&self) -> Vec<CpuId>;

    fn cpu(&self, id: CpuId) -> Option<&Cpu>;

    fn cpu_mut(&mut self, id: CpuId) -> Option<&mut Cpu>;

    /// Returns a disjoint borrow of one CPU core and the physical bus for side-effect-free inspection.
    fn cpu_and_bus_mut(&mut self, id: CpuId) -> Option<(&Cpu, &mut AddressSpace)>;

    /// Executes one architectural step, advances clocks and due timers, and polls power requests.
    fn step_one(&mut self) -> StepOutcome;

    /// Executes up to `max_steps` architectural steps in a tight downcount-to-next-event batch,
    /// stopping early on [`StepStatus::Idle`], [`StepStatus::Checkstop`], or any [`PowerRequest`].
    fn step_batch(&mut self, max_steps: u32) -> BatchOutcome {
        let mut steps_retired = 0u32;
        let mut cycles_retired = 0u64;
        let mut cpu = CpuId(0);
        let mut last_status = StepStatus::Idle;
        for _ in 0..max_steps {
            let out = self.step_one();
            cpu = out.cpu;
            last_status = out.status;
            if let StepStatus::Retired { cycles } = out.status {
                steps_retired = steps_retired.saturating_add(1);
                cycles_retired = cycles_retired.saturating_add(u64::from(cycles));
            }
            if out.power.is_some() || !matches!(out.status, StepStatus::Retired { .. }) {
                return BatchOutcome {
                    cpu,
                    steps_retired,
                    cycles_retired,
                    last_status,
                    power: out.power,
                };
            }
        }
        BatchOutcome {
            cpu,
            steps_retired,
            cycles_retired,
            last_status,
            power: None,
        }
    }

    /// Fast-forwards virtual time during low-power idle, ticking timebases and firing due timers.
    fn advance_idle(&mut self, target: VirtTime);

    /// Resets the board (`hard == true` performs full power-on reset; `false` asserts `SRESET`).
    fn reset(&mut self, hard: bool);

    /// Delivers a bus-agnostic host keyboard or mouse event to the board's attached input bus.
    fn inject_input(&mut self, _event: HostInputEvent) {}

    /// Exports the board's current battery-backed NVRAM contents for host persistence, if present.
    fn export_nvram(&self) -> Option<Vec<u8>> {
        None
    }

    /// Exports the board's current battery-backed PRAM contents for host persistence, if present.
    fn export_pram(&self) -> Option<Vec<u8>> {
        None
    }

    /// Inserts removable media into the named storage slot (for example `"ide1-master"`).
    fn insert_media(
        &mut self,
        slot_id: &str,
        _backend: Box<dyn BlockBackend>,
    ) -> Result<(), String> {
        Err(format!(
            "storage slot '{slot_id}' does not support media insertion"
        ))
    }

    /// Ejects removable media from the named storage slot.
    fn eject_media(&mut self, slot_id: &str) -> Result<(), String> {
        Err(format!(
            "storage slot '{slot_id}' does not support media ejection"
        ))
    }

    /// Drains slot identifiers whose removable media was ejected by guest software since the last poll.
    fn take_guest_ejected_slots(&mut self) -> Vec<String> {
        Vec::new()
    }

    /// Cumulative completed storage I/O operations across all attached storage controllers.
    fn storage_io_ops(&self) -> u64 {
        self.hdd_io_ops()
            .saturating_add(self.cd_io_ops())
            .saturating_add(self.fdd_io_ops())
    }

    /// Cumulative completed hard disk I/O operations (ATA and SCSI disks).
    fn hdd_io_ops(&self) -> u64 {
        0
    }

    /// Cumulative completed optical drive I/O operations (ATAPI and SCSI CD-ROMs).
    fn cd_io_ops(&self) -> u64 {
        0
    }

    /// Cumulative completed floppy drive I/O operations.
    fn fdd_io_ops(&self) -> u64 {
        0
    }

    /// Hot-swaps the Layer 2 network backend attached to the named NIC slot (for example `"ethernet0"`).
    fn replace_net_backend(
        &mut self,
        slot_id: &str,
        _backend: Box<dyn NetBackend>,
    ) -> Result<(), String> {
        Err(format!(
            "network slot '{slot_id}' does not exist on this board"
        ))
    }

    /// Cumulative Ethernet frames transmitted or received across all attached NICs.
    fn net_io_ops(&self) -> u64 {
        0
    }
}

/// Board constructor paired with its static [`MachineDescriptor`].
pub trait MachineBuilder: Send + Sync {
    fn descriptor(&self) -> &'static MachineDescriptor;

    fn build(
        &self,
        spec: &MachineSpec,
        resources: BuildResources,
    ) -> Result<Box<dyn Machine>, BuildError>;
}

/// Instance-owned registry keeping [`MachineCatalog`] metadata and [`MachineBuilder`] entries in lockstep.
#[derive(Default)]
pub struct MachineFactory {
    catalog: MachineCatalog,
    builders: BTreeMap<&'static str, Box<dyn MachineBuilder>>,
}

impl MachineFactory {
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers `builder` and its [`MachineDescriptor`], returning `false` on duplicate [`MachineId`].
    pub fn register(&mut self, builder: Box<dyn MachineBuilder>) -> bool {
        let desc = builder.descriptor();
        if !self.catalog.register(desc) {
            return false;
        }
        self.builders.insert(desc.id.0, builder);
        true
    }

    pub fn catalog(&self) -> &MachineCatalog {
        &self.catalog
    }

    pub fn len(&self) -> usize {
        self.builders.len()
    }

    pub fn is_empty(&self) -> bool {
        self.builders.is_empty()
    }

    /// Validates `spec` against registered catalogs and constructs the matching [`Machine`].
    pub fn build(
        &self,
        spec: &MachineSpec,
        devices: &DeviceCatalog,
        resources: BuildResources,
    ) -> Result<Box<dyn Machine>, BuildError> {
        let desc = validate_spec(spec, &self.catalog, devices).map_err(BuildError::Validation)?;
        let builder = self
            .builders
            .get(desc.id.0)
            .ok_or_else(|| BuildError::UnsupportedMachine(spec.machine_id.clone()))?;
        builder.build(spec, resources)
    }
}

#[cfg(test)]
mod tests {
    use rustyppc_core::snapshot::{SnapshotReader, SnapshotResult, SnapshotWriter};
    use rustyppc_core::time::ClockDomain;
    use rustyppc_cpu::ppc::{Ppc32Cpu, mpc750};

    use super::*;
    use crate::catalog::machine::{CpuTopology, MachineFamily, MemoryTopology, RomSpec};

    const DUMMY_DESC: MachineDescriptor = MachineDescriptor {
        id: MachineId("test.dummy-board"),
        name: "Dummy Board",
        year: 1998,
        family: MachineFamily::OldWorld,
        cpu: CpuTopology {
            allowed_models: &["mpc750"],
            allowed_clocks: &[],
            default_clock_mhz: 266,
            min_cpus: 1,
            max_cpus: 1,
            default_bus_clock: ClockDomain::new(200_000_000, 3).unwrap(),
            default_timebase_clock: ClockDomain::new(50_000_000, 3).unwrap(),
        },
        memory: MemoryTopology {
            dimm_slots: 1,
            allowed_dimm_mib: &[32],
            min_total_mib: 32,
            max_total_mib: 32,
        },
        rom: RomSpec {
            label: "ROM",
            allowed_sizes: &[4096],
            required: false,
        },
        slots: &[],
    };

    struct DummyMachine {
        cpu: Cpu,
        bus: AddressSpace,
    }

    impl Snapshotable for DummyMachine {
        fn snapshot_id(&self) -> &'static str {
            "test.dummy_machine"
        }
        fn save_state(&self, _writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
            Ok(())
        }
        fn load_state(
            &mut self,
            _version: u32,
            _reader: &mut dyn SnapshotReader,
        ) -> SnapshotResult<()> {
            Ok(())
        }
    }

    impl Machine for DummyMachine {
        fn machine_id(&self) -> MachineId {
            DUMMY_DESC.id
        }
        fn now(&self) -> VirtTime {
            VirtTime::ZERO
        }
        fn next_wakeup(&self) -> Option<VirtTime> {
            None
        }
        fn cpu_ids(&self) -> Vec<CpuId> {
            vec![CpuId(0)]
        }
        fn cpu(&self, id: CpuId) -> Option<&Cpu> {
            (id == CpuId(0)).then_some(&self.cpu)
        }
        fn cpu_mut(&mut self, id: CpuId) -> Option<&mut Cpu> {
            (id == CpuId(0)).then_some(&mut self.cpu)
        }
        fn cpu_and_bus_mut(&mut self, id: CpuId) -> Option<(&Cpu, &mut AddressSpace)> {
            (id == CpuId(0)).then_some((&self.cpu, &mut self.bus))
        }
        fn step_one(&mut self) -> StepOutcome {
            StepOutcome {
                cpu: CpuId(0),
                status: StepStatus::Idle,
                power: None,
            }
        }
        fn advance_idle(&mut self, _target: VirtTime) {}
        fn reset(&mut self, _hard: bool) {}
    }

    struct DummyBuilder;

    impl MachineBuilder for DummyBuilder {
        fn descriptor(&self) -> &'static MachineDescriptor {
            &DUMMY_DESC
        }
        fn build(
            &self,
            _spec: &MachineSpec,
            _resources: BuildResources,
        ) -> Result<Box<dyn Machine>, BuildError> {
            Ok(Box::new(DummyMachine {
                cpu: Cpu::ppc32(Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0)),
                bus: AddressSpace::new(),
            }))
        }
    }

    #[test]
    fn factory_syncs_catalog_validates_spec_and_builds_machine() {
        let mut factory = MachineFactory::new();
        let devices = DeviceCatalog::new();

        assert!(factory.register(Box::new(DummyBuilder)));
        assert!(!factory.register(Box::new(DummyBuilder)));
        assert_eq!(factory.len(), 1);
        assert_eq!(factory.catalog().get("test.dummy-board"), Some(&DUMMY_DESC));

        // Invalid spec fails in validation before builder executes.
        let bad_spec = MachineSpec::new("test.dummy-board", "mpc7455");
        assert!(matches!(
            factory.build(&bad_spec, &devices, BuildResources::default()),
            Err(BuildError::Validation(_))
        ));

        // Valid spec builds cleanly and supports split cpu + bus inspection borrow.
        let mut good_spec = MachineSpec::new("test.dummy-board", "mpc750");
        good_spec.dimm_mib = vec![32];
        let mut machine = factory
            .build(&good_spec, &devices, BuildResources::default())
            .unwrap();
        assert_eq!(machine.machine_id(), DUMMY_DESC.id);
        assert!(machine.cpu_and_bus_mut(CpuId(0)).is_some());
    }
}
