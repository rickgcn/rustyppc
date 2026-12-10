//! Generic metadata-driven validator for [`MachineSpec`].
//!
//! Validates CPU, DIMM memory topology, ROM size, slot compatibility, and per-device
//! parameter schemas purely from [`MachineCatalog`] and [`DeviceCatalog`] without
//! hardcoding any specific machine board or expansion device.

use std::collections::BTreeSet;
use std::error::Error;
use std::fmt;

use crate::catalog::device::{BusKind, DeviceCatalog, DeviceCategory, ParamKind, ParamValue};
use crate::catalog::machine::{MachineCatalog, MachineDescriptor};
use crate::spec::{CURRENT_SCHEMA_VERSION, MachineSpec};

/// Structured configuration violation produced by [`validate_spec`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ValidationError {
    UnsupportedSchemaVersion {
        found: u32,
        max_supported: u32,
    },
    UnknownMachine {
        machine_id: String,
    },
    UnsupportedCpuModel {
        machine_id: &'static str,
        model: String,
    },
    UnsupportedCpuClock {
        machine_id: &'static str,
        mhz: u32,
    },
    CpuCountOutOfRange {
        count: u16,
        min: u16,
        max: u16,
    },
    TooManyDimmSlots {
        provided: usize,
        max: usize,
    },
    InvalidDimmSize {
        slot: usize,
        size_mib: u32,
    },
    TotalMemoryOutOfRange {
        total_mib: u32,
        min_mib: u32,
        max_mib: u32,
    },
    MissingRequiredRom {
        label: &'static str,
    },
    InvalidRomSize {
        size_bytes: usize,
    },
    UnknownSlot {
        slot_id: String,
    },
    DuplicateSlot {
        slot_id: String,
    },
    MissingRequiredSlot {
        slot_id: &'static str,
    },
    UnknownDevice {
        slot_id: String,
        device_id: String,
    },
    BusMismatch {
        slot_id: String,
        slot_bus: BusKind,
        device_id: &'static str,
        device_bus: BusKind,
    },
    CategoryMismatch {
        slot_id: String,
        device_id: &'static str,
        category: DeviceCategory,
    },
    UnknownParam {
        slot_id: String,
        device_id: &'static str,
        key: String,
    },
    MissingRequiredParam {
        slot_id: String,
        device_id: &'static str,
        key: &'static str,
    },
    InvalidParamType {
        slot_id: String,
        key: &'static str,
    },
    ParamIntOutOfRange {
        slot_id: String,
        key: &'static str,
        value: i64,
        min: i64,
        max: i64,
    },
    InvalidEnumParam {
        slot_id: String,
        key: &'static str,
        value: String,
    },
}

impl fmt::Display for ValidationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnsupportedSchemaVersion {
                found,
                max_supported,
            } => write!(
                f,
                "unsupported schema version {found} (max supported: {max_supported})"
            ),
            Self::UnknownMachine { machine_id } => write!(f, "unknown machine '{machine_id}'"),
            Self::UnsupportedCpuModel { machine_id, model } => {
                write!(f, "CPU model '{model}' is not supported by '{machine_id}'")
            }
            Self::UnsupportedCpuClock { machine_id, mhz } => {
                write!(f, "CPU clock {mhz} MHz is not supported by '{machine_id}'")
            }
            Self::CpuCountOutOfRange { count, min, max } => {
                write!(f, "CPU count {count} outside allowed range {min}..={max}")
            }
            Self::TooManyDimmSlots { provided, max } => {
                write!(
                    f,
                    "{provided} DIMMs specified, but board has only {max} slots"
                )
            }
            Self::InvalidDimmSize { slot, size_mib } => {
                write!(f, "invalid DIMM size {size_mib} MiB in slot {slot}")
            }
            Self::TotalMemoryOutOfRange {
                total_mib,
                min_mib,
                max_mib,
            } => write!(
                f,
                "total RAM {total_mib} MiB outside allowed range {min_mib}..={max_mib} MiB"
            ),
            Self::MissingRequiredRom { label } => write!(f, "missing required ROM '{label}'"),
            Self::InvalidRomSize { size_bytes } => {
                write!(f, "invalid ROM size {size_bytes} bytes")
            }
            Self::UnknownSlot { slot_id } => write!(f, "unknown slot '{slot_id}'"),
            Self::DuplicateSlot { slot_id } => {
                write!(f, "duplicate attachment in slot '{slot_id}'")
            }
            Self::MissingRequiredSlot { slot_id } => {
                write!(f, "missing required device in slot '{slot_id}'")
            }
            Self::UnknownDevice { slot_id, device_id } => {
                write!(f, "unknown device '{device_id}' in slot '{slot_id}'")
            }
            Self::BusMismatch {
                slot_id,
                slot_bus,
                device_id,
                device_bus,
            } => write!(
                f,
                "device '{device_id}' (bus {device_bus}) cannot attach to slot '{slot_id}' (bus {slot_bus})"
            ),
            Self::CategoryMismatch {
                slot_id,
                device_id,
                category,
            } => write!(
                f,
                "device '{device_id}' (category {category:?}) not permitted in slot '{slot_id}'"
            ),
            Self::UnknownParam {
                slot_id,
                device_id,
                key,
            } => write!(
                f,
                "unknown parameter '{key}' for device '{device_id}' in slot '{slot_id}'"
            ),
            Self::MissingRequiredParam {
                slot_id,
                device_id,
                key,
            } => write!(
                f,
                "missing required parameter '{key}' for device '{device_id}' in slot '{slot_id}'"
            ),
            Self::InvalidParamType { slot_id, key } => {
                write!(f, "invalid type for parameter '{key}' in slot '{slot_id}'")
            }
            Self::ParamIntOutOfRange {
                slot_id,
                key,
                value,
                min,
                max,
            } => write!(
                f,
                "parameter '{key}' value {value} in slot '{slot_id}' outside {min}..={max}"
            ),
            Self::InvalidEnumParam {
                slot_id,
                key,
                value,
            } => write!(
                f,
                "invalid enum value '{value}' for parameter '{key}' in slot '{slot_id}'"
            ),
        }
    }
}

impl Error for ValidationError {}

/// Validates `spec` against `machines` and `devices`, accumulating all violations in one pass.
///
/// Returns the resolved [`MachineDescriptor`] on success, or a non-empty list of
/// [`ValidationError`] items on failure.
pub fn validate_spec(
    spec: &MachineSpec,
    machines: &MachineCatalog,
    devices: &DeviceCatalog,
) -> Result<&'static MachineDescriptor, Vec<ValidationError>> {
    let mut errors = Vec::new();

    if spec.schema_version == 0 || spec.schema_version > CURRENT_SCHEMA_VERSION {
        errors.push(ValidationError::UnsupportedSchemaVersion {
            found: spec.schema_version,
            max_supported: CURRENT_SCHEMA_VERSION,
        });
    }

    let Some(machine) = machines.get(&spec.machine_id) else {
        errors.push(ValidationError::UnknownMachine {
            machine_id: spec.machine_id.clone(),
        });
        return Err(errors);
    };

    validate_cpu(spec, machine, &mut errors);
    validate_memory(spec, machine, &mut errors);
    validate_rom(spec, machine, &mut errors);
    validate_slots(spec, machine, devices, &mut errors);

    if errors.is_empty() {
        Ok(machine)
    } else {
        Err(errors)
    }
}

fn validate_cpu(
    spec: &MachineSpec,
    machine: &'static MachineDescriptor,
    errors: &mut Vec<ValidationError>,
) {
    if !machine
        .cpu
        .allowed_models
        .iter()
        .any(|&m| m == spec.cpu_model)
    {
        errors.push(ValidationError::UnsupportedCpuModel {
            machine_id: machine.id.0,
            model: spec.cpu_model.clone(),
        });
    }
    if let Some(mhz) = spec.cpu_clock_mhz
        && !machine.cpu.allowed_clocks.is_empty()
        && machine.cpu.find_clock(mhz).is_none()
    {
        errors.push(ValidationError::UnsupportedCpuClock {
            machine_id: machine.id.0,
            mhz,
        });
    }
    if spec.cpu_count < machine.cpu.min_cpus || spec.cpu_count > machine.cpu.max_cpus {
        errors.push(ValidationError::CpuCountOutOfRange {
            count: spec.cpu_count,
            min: machine.cpu.min_cpus,
            max: machine.cpu.max_cpus,
        });
    }
}

fn validate_memory(
    spec: &MachineSpec,
    machine: &'static MachineDescriptor,
    errors: &mut Vec<ValidationError>,
) {
    if spec.dimm_mib.len() > machine.memory.dimm_slots {
        errors.push(ValidationError::TooManyDimmSlots {
            provided: spec.dimm_mib.len(),
            max: machine.memory.dimm_slots,
        });
    }
    for (slot, &size_mib) in spec.dimm_mib.iter().enumerate() {
        if !machine.memory.allowed_dimm_mib.contains(&size_mib) {
            errors.push(ValidationError::InvalidDimmSize { slot, size_mib });
        }
    }
    let total_mib = spec.total_memory_mib();
    if total_mib < machine.memory.min_total_mib || total_mib > machine.memory.max_total_mib {
        errors.push(ValidationError::TotalMemoryOutOfRange {
            total_mib,
            min_mib: machine.memory.min_total_mib,
            max_mib: machine.memory.max_total_mib,
        });
    }
}

fn validate_rom(
    spec: &MachineSpec,
    machine: &'static MachineDescriptor,
    errors: &mut Vec<ValidationError>,
) {
    match spec.rom_size_bytes {
        None if machine.rom.required => {
            errors.push(ValidationError::MissingRequiredRom {
                label: machine.rom.label,
            });
        }
        Some(size_bytes) if !machine.rom.allowed_sizes.contains(&size_bytes) => {
            errors.push(ValidationError::InvalidRomSize { size_bytes });
        }
        _ => {}
    }
}

fn validate_slots(
    spec: &MachineSpec,
    machine: &'static MachineDescriptor,
    devices: &DeviceCatalog,
    errors: &mut Vec<ValidationError>,
) {
    let mut seen_slots = BTreeSet::new();

    for attach in &spec.slots {
        if !seen_slots.insert(attach.slot_id.as_str()) {
            errors.push(ValidationError::DuplicateSlot {
                slot_id: attach.slot_id.clone(),
            });
            continue;
        }

        let Some(slot_desc) = machine.find_slot(&attach.slot_id) else {
            errors.push(ValidationError::UnknownSlot {
                slot_id: attach.slot_id.clone(),
            });
            continue;
        };

        let Some(dev_desc) = devices.get(&attach.device_id) else {
            errors.push(ValidationError::UnknownDevice {
                slot_id: attach.slot_id.clone(),
                device_id: attach.device_id.clone(),
            });
            continue;
        };

        if dev_desc.bus != slot_desc.bus {
            errors.push(ValidationError::BusMismatch {
                slot_id: attach.slot_id.clone(),
                slot_bus: slot_desc.bus,
                device_id: dev_desc.id.0,
                device_bus: dev_desc.bus,
            });
        }

        if !slot_desc.allowed_categories.is_empty()
            && !slot_desc.allowed_categories.contains(&dev_desc.category)
        {
            errors.push(ValidationError::CategoryMismatch {
                slot_id: attach.slot_id.clone(),
                device_id: dev_desc.id.0,
                category: dev_desc.category,
            });
        }

        validate_params(
            &attach.slot_id,
            dev_desc.id.0,
            dev_desc.params,
            &attach.params,
            errors,
        );
    }

    for slot in machine.slots {
        if slot.required && !seen_slots.contains(slot.id) {
            errors.push(ValidationError::MissingRequiredSlot { slot_id: slot.id });
        }
    }
}

fn validate_params(
    slot_id: &str,
    device_id: &'static str,
    schema: &'static [crate::catalog::device::ParamSpec],
    provided: &std::collections::BTreeMap<String, ParamValue>,
    errors: &mut Vec<ValidationError>,
) {
    for key in provided.keys() {
        if !schema.iter().any(|p| p.key == key.as_str()) {
            errors.push(ValidationError::UnknownParam {
                slot_id: slot_id.to_owned(),
                device_id,
                key: key.clone(),
            });
        }
    }

    for param in schema {
        let Some(val) = provided.get(param.key) else {
            if param.required {
                errors.push(ValidationError::MissingRequiredParam {
                    slot_id: slot_id.to_owned(),
                    device_id,
                    key: param.key,
                });
            }
            continue;
        };

        match (param.kind, val) {
            (ParamKind::Bool, ParamValue::Bool(_))
            | (ParamKind::String | ParamKind::Path, ParamValue::String(_)) => {}
            (ParamKind::Int { min, max }, ParamValue::Int(n)) => {
                if *n < min || *n > max {
                    errors.push(ValidationError::ParamIntOutOfRange {
                        slot_id: slot_id.to_owned(),
                        key: param.key,
                        value: *n,
                        min,
                        max,
                    });
                }
            }
            (ParamKind::Enum(allowed), ParamValue::String(s)) => {
                if !allowed.contains(&s.as_str()) {
                    errors.push(ValidationError::InvalidEnumParam {
                        slot_id: slot_id.to_owned(),
                        key: param.key,
                        value: s.clone(),
                    });
                }
            }
            _ => {
                errors.push(ValidationError::InvalidParamType {
                    slot_id: slot_id.to_owned(),
                    key: param.key,
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use rustyppc_core::time::ClockDomain;

    use super::*;
    use crate::catalog::device::{DeviceDescriptor, DeviceId, ParamDefault, ParamSpec};
    use crate::catalog::machine::{
        CpuTopology, MachineFamily, MachineId, MemoryTopology, RomSpec, SlotDescriptor,
    };
    use crate::spec::SlotAttachment;

    const BOARD_SLOTS: [SlotDescriptor; 3] = [
        SlotDescriptor {
            id: "pci0",
            label: "PCI Slot 0",
            bus: BusKind::PCI32,
            allowed_categories: &[],
            required: false,
        },
        SlotDescriptor {
            id: "ide0-master",
            label: "IDE Channel 0 Master",
            bus: BusKind::IDE,
            allowed_categories: &[DeviceCategory::Storage],
            required: false,
        },
        SlotDescriptor {
            id: "personality",
            label: "Personality Card",
            bus: BusKind::PERSONALITY,
            allowed_categories: &[DeviceCategory::Audio],
            required: true,
        },
    ];

    const TEST_BOARD: MachineDescriptor = MachineDescriptor {
        id: MachineId("test.sample-board"),
        name: "Synthetic Test Board",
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
            dimm_slots: 3,
            allowed_dimm_mib: &[0, 32, 64, 128, 256],
            min_total_mib: 32,
            max_total_mib: 768,
        },
        rom: RomSpec {
            label: "System ROM",
            allowed_sizes: &[4 * 1024 * 1024],
            required: true,
        },
        slots: &BOARD_SLOTS,
    };

    const VIDEO_PARAMS: [ParamSpec; 2] = [
        ParamSpec {
            key: "vram_mib",
            label: "VRAM (MiB)",
            kind: ParamKind::Int { min: 2, max: 6 },
            required: false,
            default: Some(ParamDefault::Int(6)),
        },
        ParamSpec {
            key: "monitor",
            label: "Monitor Sense",
            kind: ParamKind::Enum(&["vga", "apple17", "none"]),
            required: true,
            default: Some(ParamDefault::Str("vga")),
        },
    ];

    const DEV_VIDEO: DeviceDescriptor = DeviceDescriptor {
        id: DeviceId("video.sample-pci"),
        name: "Sample PCI Video",
        category: DeviceCategory::Video,
        bus: BusKind::PCI32,
        params: &VIDEO_PARAMS,
    };

    const DEV_DISK: DeviceDescriptor = DeviceDescriptor {
        id: DeviceId("storage.sample-ata"),
        name: "Sample ATA Disk",
        category: DeviceCategory::Storage,
        bus: BusKind::IDE,
        params: &[],
    };

    const DEV_AUDIO: DeviceDescriptor = DeviceDescriptor {
        id: DeviceId("audio.sample-pers"),
        name: "Sample Personality Audio",
        category: DeviceCategory::Audio,
        bus: BusKind::PERSONALITY,
        params: &[],
    };

    fn catalogs() -> (MachineCatalog, DeviceCatalog) {
        let mut machines = MachineCatalog::new();
        assert!(machines.register(&TEST_BOARD));
        let mut devices = DeviceCatalog::new();
        assert!(devices.register(&DEV_VIDEO));
        assert!(devices.register(&DEV_DISK));
        assert!(devices.register(&DEV_AUDIO));
        (machines, devices)
    }

    #[test]
    fn valid_spec_passes_and_returns_machine_descriptor() {
        let (machines, devices) = catalogs();
        let mut spec = MachineSpec::new("test.sample-board", "mpc750");
        spec.dimm_mib = vec![128, 0, 0];
        spec.rom_size_bytes = Some(4 * 1024 * 1024);
        spec.slots = vec![
            SlotAttachment::new("personality", "audio.sample-pers"),
            SlotAttachment::new("pci0", "video.sample-pci")
                .with_param("vram_mib", ParamValue::Int(6))
                .with_param("monitor", ParamValue::String("apple17".into())),
            SlotAttachment::new("ide0-master", "storage.sample-ata"),
        ];

        let desc = validate_spec(&spec, &machines, &devices).unwrap();
        assert_eq!(desc.id, MachineId("test.sample-board"));
    }

    #[test]
    fn validator_collects_cpu_dimm_rom_slot_and_param_violations() {
        let (machines, devices) = catalogs();
        let mut spec = MachineSpec::new("test.sample-board", "mpc7455");
        spec.schema_version = 99;
        spec.cpu_count = 2;
        spec.dimm_mib = vec![16, 0, 0, 0]; // too many slots, invalid 16 MiB, total < 32 MiB
        spec.rom_size_bytes = Some(1024); // wrong ROM size
        spec.slots = vec![
            // Bus mismatch: IDE disk in PCI slot
            SlotAttachment::new("pci0", "storage.sample-ata"),
            // Duplicate slot
            SlotAttachment::new("pci0", "video.sample-pci"),
            // Unknown slot
            SlotAttachment::new("agp0", "video.sample-pci"),
            // Valid slot & bus, but bad params: missing required `monitor`, out-of-range `vram_mib`, unknown `foo`
            SlotAttachment::new("ide0-master", "video.sample-pci")
                .with_param("vram_mib", ParamValue::Int(64))
                .with_param("foo", ParamValue::Bool(true)),
        ];
        // Note: required slot `personality` is also omitted.

        let errs = validate_spec(&spec, &machines, &devices).unwrap_err();
        assert!(errs.contains(&ValidationError::UnsupportedSchemaVersion {
            found: 99,
            max_supported: CURRENT_SCHEMA_VERSION,
        }));
        assert!(errs.contains(&ValidationError::UnsupportedCpuModel {
            machine_id: "test.sample-board",
            model: "mpc7455".into(),
        }));
        assert!(errs.contains(&ValidationError::CpuCountOutOfRange {
            count: 2,
            min: 1,
            max: 1,
        }));
        assert!(errs.contains(&ValidationError::TooManyDimmSlots {
            provided: 4,
            max: 3,
        }));
        assert!(errs.contains(&ValidationError::InvalidDimmSize {
            slot: 0,
            size_mib: 16,
        }));
        assert!(errs.contains(&ValidationError::TotalMemoryOutOfRange {
            total_mib: 16,
            min_mib: 32,
            max_mib: 768,
        }));
        assert!(errs.contains(&ValidationError::InvalidRomSize { size_bytes: 1024 }));
        assert!(errs.contains(&ValidationError::DuplicateSlot {
            slot_id: "pci0".into(),
        }));
        assert!(errs.contains(&ValidationError::UnknownSlot {
            slot_id: "agp0".into(),
        }));
        assert!(errs.contains(&ValidationError::MissingRequiredSlot {
            slot_id: "personality",
        }));
        assert!(errs.contains(&ValidationError::BusMismatch {
            slot_id: "pci0".into(),
            slot_bus: BusKind::PCI32,
            device_id: "storage.sample-ata",
            device_bus: BusKind::IDE,
        }));
        assert!(errs.contains(&ValidationError::CategoryMismatch {
            slot_id: "ide0-master".into(),
            device_id: "video.sample-pci",
            category: DeviceCategory::Video,
        }));
        assert!(errs.contains(&ValidationError::MissingRequiredParam {
            slot_id: "ide0-master".into(),
            device_id: "video.sample-pci",
            key: "monitor",
        }));
        assert!(errs.contains(&ValidationError::ParamIntOutOfRange {
            slot_id: "ide0-master".into(),
            key: "vram_mib",
            value: 64,
            min: 2,
            max: 6,
        }));
        assert!(errs.contains(&ValidationError::UnknownParam {
            slot_id: "ide0-master".into(),
            device_id: "video.sample-pci",
            key: "foo".into(),
        }));
    }
}
