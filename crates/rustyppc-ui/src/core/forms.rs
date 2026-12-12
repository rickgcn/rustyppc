//! Toolkit-agnostic declarative form models for New Machine Wizard and Machine Settings.
//!
//! Controllers construct pure-data [`FormSection`] / [`FormField`] trees directly from
//! `MachineCatalog`, `DeviceCatalog`, and [`rustyppc_machine::validate::validate_spec`] so every
//! native OS shell renders each field kind once without duplicating hardware validation rules.

use std::fs;
use std::path::Path;

use rustyppc_devices::video::monitor::MonitorPreset;
use rustyppc_machine::catalog::device::{
    BusKind, DeviceCatalog, DeviceCategory, DeviceDescriptor, ParamDefault, ParamKind,
};
use rustyppc_machine::catalog::machine::{MachineCatalog, MachineDescriptor, SlotDescriptor};
use rustyppc_machine::catalog::storage::{
    ATA_DISK_ID, ATAPI_CDROM_ID, FLOPPY_DRIVE_ID, SCSI_CDROM_ID, SCSI_DISK_ID,
};
use rustyppc_machine::validate::validate_spec;
use rustyppc_vmm::net::switch::SwitchInfo;

use crate::core::store::{
    FilterMode, LibraryPrefs, RomCheck, ScaleMode, SerialBackendKind, StoredSwitchMode, ThemeMode,
    VmLibrary, VmProfile, default_storage_slots, format_bytes, parse_mac_address,
    resolve_profile_path, split_dimms_for_ram, validate_rom_path,
};

/// Availability state of a command, menu item, toolbar button, or form field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Enabled {
    Yes,
    No(&'static str),
}

impl Enabled {
    pub const fn is_enabled(self) -> bool {
        matches!(self, Self::Yes)
    }

    pub const fn reason(self) -> Option<&'static str> {
        match self {
            Self::Yes => None,
            Self::No(r) => Some(r),
        }
    }
}

/// Stable identifier linking a rendered shell widget back to a controller action.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FieldId {
    VmName,
    VmNotes,
    MachineBoard,
    CpuModel,
    CpuClockMhz,
    CpuEngine,
    RtcClock,
    DimmSlots,
    RomPath,
    ScaleMode,
    FilterMode,
    SerialABackend,
    SerialATcpPort,
    SerialALogPath,
    OnboardVideoVram,
    OnboardVideoMonitor,
    FastIdle,
    GdbPort,
    NvramState,
    PramState,
    AppTheme,
    LibraryLocation,
    AppSwitchSelect,
    AppSwitchActions,
    AppSwitchName,
    AppSwitchMode,
    AppSwitchGateway,
    AppSwitchPrefixLen,
    AppSwitchDhcpEnabled,
    AppSwitchDhcpStart,
    AppSwitchDhcpEnd,
    AppSwitchTftpRoot,
    AppSwitchBootFile,
    AppSwitchNfsRoot,
    AppSwitchNfsExport,
    AppSwitchStatus,
    EthSwitch,
    EthConnected,
    EthMac,
    EthActions,
    StorageDevice(u8),
    StorageImage(u8),
    StorageReadOnly(u8),
    StorageActions(u8),
    ExpansionDevice(u8),
    ExpansionParam(u8, u8),
    NewDiskPath,
    NewDiskSizeMib,
}

/// Secondary button identifier inside an [`FieldKind::ActionRow`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FieldActionId {
    ResetNvram,
    ImportNvram,
    ExportNvram,
    ResetPram,
    ImportPram,
    ExportPram,
    OpenLibraryFolder,
    AddVirtualSwitch,
    DeleteVirtualSwitch,
    StartSwitchPcap,
    StopSwitchPcap,
    GenerateMacAddress,
    NewDiskImage(u8),
    NewFloppyImage(u8),
    EjectDiscImage(u8),
}

/// One clickable action inside a managed-state row.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FieldAction {
    pub id: FieldActionId,
    pub label: &'static str,
    pub enabled: Enabled,
}

/// Visual tone for inline field validation hints.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StatusTone {
    Neutral,
    Ok,
    Warn,
    Error,
}

/// Optional inline status badge shown under a field (such as ROM size validation).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FieldStatus {
    pub tone: StatusTone,
    pub text: String,
}

/// Choice item for [`FieldKind::Select`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SelectOption {
    pub value: String,
    pub label: String,
    pub subtitle: Option<String>,
}

/// Declarative widget kind rendered natively by each OS shell.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FieldKind {
    Text {
        value: String,
        placeholder: &'static str,
        multiline: bool,
    },
    PathPicker {
        value: String,
        placeholder: &'static str,
        browse_label: &'static str,
        secondary_action: Option<FieldAction>,
        status: Option<FieldStatus>,
    },
    Select {
        options: Vec<SelectOption>,
        selected: usize,
    },
    IntNumber {
        value: u32,
        min: u32,
        max: u32,
    },
    Checkbox {
        checked: bool,
    },
    DimmEditor {
        dimms: Vec<u32>,
        allowed_dimm_mib: Vec<u32>,
        min_total_mib: u32,
        max_total_mib: u32,
        error: Option<String>,
    },
    ActionRow {
        status: String,
        actions: Vec<FieldAction>,
    },
    ReadOnly {
        value: String,
    },
}

/// Single labeled form field.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FormField {
    pub id: FieldId,
    pub label: &'static str,
    pub help: &'static str,
    pub enabled: Enabled,
    pub kind: FieldKind,
}

/// Logical group of related form fields rendered as a card/section.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FormSection {
    pub title: &'static str,
    pub fields: Vec<FormField>,
}

/// Sidebar categories for the global Application Settings window (`File -> Settings`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AppSettingsCategory {
    General,
    Display,
    VirtualSwitches,
}

impl AppSettingsCategory {
    pub const ALL: [Self; 3] = [Self::General, Self::Display, Self::VirtualSwitches];

    pub const fn label(self) -> &'static str {
        match self {
            Self::General => "General",
            Self::Display => "Display",
            Self::VirtualSwitches => "Virtual Switches",
        }
    }
}

/// Settings sidebar categories for the per-VM Settings window (`Machine -> VM Settings`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SettingsCategory {
    General,
    System,
    Firmware,
    Display,
    Storage,
    Network,
    Devices,
    ExpansionSlots,
    Debug,
}

impl SettingsCategory {
    pub const ALL: [Self; 9] = [
        Self::General,
        Self::System,
        Self::Firmware,
        Self::Display,
        Self::Storage,
        Self::Network,
        Self::Devices,
        Self::ExpansionSlots,
        Self::Debug,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            Self::General => "General",
            Self::System => "System",
            Self::Firmware => "Firmware & NVRAM",
            Self::Display => "Display",
            Self::Storage => "Storage",
            Self::Network => "Network",
            Self::Devices => "Serial Devices",
            Self::ExpansionSlots => "Expansion Slots",
            Self::Debug => "Debug",
        }
    }
}

/// Step index in the New Machine creation wizard.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WizardStep {
    Machine,
    Hardware,
    Firmware,
    Identity,
}

impl WizardStep {
    pub const ALL: [Self; 4] = [
        Self::Machine,
        Self::Hardware,
        Self::Firmware,
        Self::Identity,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Machine => "1. Machine",
            Self::Hardware => "2. Hardware",
            Self::Firmware => "3. Firmware",
            Self::Identity => "4. Name & Create",
        }
    }

    pub const fn next(self) -> Option<Self> {
        match self {
            Self::Machine => Some(Self::Hardware),
            Self::Hardware => Some(Self::Firmware),
            Self::Firmware => Some(Self::Identity),
            Self::Identity => None,
        }
    }

    pub const fn prev(self) -> Option<Self> {
        match self {
            Self::Machine => None,
            Self::Hardware => Some(Self::Machine),
            Self::Firmware => Some(Self::Hardware),
            Self::Identity => Some(Self::Firmware),
        }
    }
}

/// Mutable draft held while the New Machine wizard is open.
#[derive(Debug, Clone)]
pub struct WizardDraft {
    pub step: WizardStep,
    pub profile: VmProfile,
}

impl WizardDraft {
    pub fn new(machines: &MachineCatalog) -> Self {
        let mut profile = VmProfile::default();
        if let Some(first) = machines.iter().next() {
            profile.vm.name = first.name.to_owned();
            profile.hardware.machine_id = first.id.0.to_owned();
            if let Some(&cpu) = first.cpu.allowed_models.first() {
                profile.hardware.cpu_model = cpu.to_owned();
            }
            if !first.cpu.allowed_clocks.is_empty() {
                profile.hardware.cpu_clock_mhz = Some(first.cpu.default_clock_mhz);
            }
            let target_mib = 128u32.clamp(first.memory.min_total_mib, first.memory.max_total_mib);
            if let Ok(dimms) = split_dimms_for_ram(target_mib, &first.memory) {
                profile.hardware.dimm_mib = dimms;
            }
            profile.hardware.slots = default_storage_slots(first);
        }
        Self {
            step: WizardStep::Machine,
            profile,
        }
    }
}

/// Live validation summary shown in Wizard / Settings footers.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FormValidation {
    pub tone: StatusTone,
    pub can_submit: bool,
    pub message: String,
}

/// Validates a draft [`VmProfile`] against `MachineCatalog`, `DeviceCatalog`, and ROM presence.
pub fn validate_profile_draft(
    draft: &VmProfile,
    vm_dir: Option<&Path>,
    machines: &MachineCatalog,
    devices: &DeviceCatalog,
) -> FormValidation {
    if draft.vm.name.trim().is_empty() {
        return FormValidation {
            tone: StatusTone::Error,
            can_submit: false,
            message: "Machine name cannot be empty.".to_owned(),
        };
    }
    if draft.hardware.dimm_mib.is_empty() || draft.hardware.total_ram_mib() == 0 {
        return FormValidation {
            tone: StatusTone::Error,
            can_submit: false,
            message: "Memory configuration is invalid for the selected board.".to_owned(),
        };
    }
    let raw_mac = draft.devices.ethernet.mac_address.trim();
    if !raw_mac.is_empty()
        && let Err(msg) = parse_mac_address(raw_mac)
    {
        return FormValidation {
            tone: StatusTone::Error,
            can_submit: false,
            message: msg,
        };
    }

    let resolved_rom = match vm_dir {
        Some(dir) => draft.resolved_rom_path(dir),
        None => {
            let trimmed = draft.firmware.rom_path.trim();
            (!trimmed.is_empty()).then(|| Path::new(trimmed).to_path_buf())
        }
    };
    let rom_size = resolved_rom
        .as_deref()
        .and_then(|p| fs::metadata(p).ok())
        .filter(fs::Metadata::is_file)
        .map(|m| m.len() as usize);

    let spec = draft.to_machine_spec_in_dir(rom_size, vm_dir);
    match validate_spec(&spec, machines, devices) {
        Ok(_) => FormValidation {
            tone: StatusTone::Ok,
            can_submit: true,
            message: "Configuration valid.".to_owned(),
        },
        Err(errs) => {
            // Allow saving a profile even before the user has pointed to a ROM image.
            let only_rom_missing = errs.iter().all(|e| {
                matches!(
                    e,
                    rustyppc_machine::validate::ValidationError::MissingRequiredRom { .. }
                )
            });
            let msg = if only_rom_missing {
                "No ROM configured yet (can be added later in Settings).".to_owned()
            } else {
                errs.first()
                    .map_or_else(|| "Invalid configuration.".to_owned(), ToString::to_string)
            };
            FormValidation {
                tone: if only_rom_missing {
                    StatusTone::Warn
                } else {
                    StatusTone::Error
                },
                can_submit: only_rom_missing,
                message: msg,
            }
        }
    }
}

/// Validates global application settings (including every configured virtual switch).
pub fn validate_app_settings_draft(draft: &LibraryPrefs) -> FormValidation {
    if draft.switches.is_empty() {
        return FormValidation {
            tone: StatusTone::Error,
            can_submit: false,
            message: "At least one virtual switch must be configured.".to_owned(),
        };
    }
    for sw in &draft.switches {
        if let Err(err) = sw.to_switch_config() {
            return FormValidation {
                tone: StatusTone::Error,
                can_submit: false,
                message: err,
            };
        }
    }
    FormValidation {
        tone: StatusTone::Ok,
        can_submit: true,
        message: "Settings valid.".to_owned(),
    }
}

/// Builds declarative form sections for the active global [`AppSettingsCategory`].
pub fn build_app_settings_sections(
    draft: &LibraryPrefs,
    category: AppSettingsCategory,
    library_root: &Path,
    selected_switch_idx: usize,
    live_switch_info: Option<&SwitchInfo>,
) -> Vec<FormSection> {
    match category {
        AppSettingsCategory::General => vec![
            FormSection {
                title: "Appearance",
                fields: vec![FormField {
                    id: FieldId::AppTheme,
                    label: "Theme",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::Select {
                        options: ThemeMode::ALL
                            .iter()
                            .map(|m| SelectOption {
                                value: format!("{m:?}"),
                                label: m.label().to_owned(),
                                subtitle: None,
                            })
                            .collect(),
                        selected: ThemeMode::ALL
                            .iter()
                            .position(|&m| m == draft.theme)
                            .unwrap_or(0),
                    },
                }],
            },
            FormSection {
                title: "Library",
                fields: vec![FormField {
                    id: FieldId::LibraryLocation,
                    label: "VM Library Location",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::ActionRow {
                        status: library_root.display().to_string(),
                        actions: vec![FieldAction {
                            id: FieldActionId::OpenLibraryFolder,
                            label: "Open Folder",
                            enabled: Enabled::Yes,
                        }],
                    },
                }],
            },
        ],
        AppSettingsCategory::Display => vec![FormSection {
            title: "Viewport & Scaling",
            fields: vec![
                FormField {
                    id: FieldId::ScaleMode,
                    label: "Scaling Mode",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::Select {
                        options: ScaleMode::ALL
                            .iter()
                            .map(|m| SelectOption {
                                value: format!("{m:?}"),
                                label: m.label().to_owned(),
                                subtitle: None,
                            })
                            .collect(),
                        selected: ScaleMode::ALL
                            .iter()
                            .position(|&m| m == draft.scale_mode)
                            .unwrap_or(0),
                    },
                },
                FormField {
                    id: FieldId::FilterMode,
                    label: "Sampling Filter",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::Select {
                        options: FilterMode::ALL
                            .iter()
                            .map(|m| SelectOption {
                                value: format!("{m:?}"),
                                label: m.label().to_owned(),
                                subtitle: None,
                            })
                            .collect(),
                        selected: FilterMode::ALL
                            .iter()
                            .position(|&m| m == draft.filter_mode)
                            .unwrap_or(0),
                    },
                },
            ],
        }],
        AppSettingsCategory::VirtualSwitches => {
            let sw_idx = selected_switch_idx.min(draft.switches.len().saturating_sub(1));
            let switch_options: Vec<SelectOption> = draft
                .switches
                .iter()
                .map(|sw| SelectOption {
                    value: sw.id.clone(),
                    label: if sw.name.trim().is_empty() {
                        sw.id.clone()
                    } else {
                        sw.name.clone()
                    },
                    subtitle: Some(sw.subtitle()),
                })
                .collect();

            let attached_ports = live_switch_info.map_or(0, |info| info.ports.len());
            let is_capturing = live_switch_info.is_some_and(|info| info.pcap_path.is_some());
            let action_status = match live_switch_info {
                Some(info) => {
                    let cap = if info.pcap_path.is_some() {
                        " · Capturing .pcap"
                    } else {
                        ""
                    };
                    format!(
                        "{} attached port(s) · {} frame(s){cap}",
                        info.ports.len(),
                        info.total_frames
                    )
                }
                None => "Pending (click Save to create switch)".to_owned(),
            };

            let delete_enabled = if draft.switches.len() <= 1 {
                Enabled::No("At least one virtual switch must remain.")
            } else if attached_ports > 0 {
                Enabled::No("Disconnect attached VMs before deleting this switch.")
            } else {
                Enabled::Yes
            };

            let mut actions = vec![
                FieldAction {
                    id: FieldActionId::AddVirtualSwitch,
                    label: "New Switch",
                    enabled: Enabled::Yes,
                },
                FieldAction {
                    id: FieldActionId::DeleteVirtualSwitch,
                    label: "Delete",
                    enabled: delete_enabled,
                },
            ];
            if is_capturing {
                actions.push(FieldAction {
                    id: FieldActionId::StopSwitchPcap,
                    label: "Stop Capture",
                    enabled: Enabled::Yes,
                });
            } else {
                actions.push(FieldAction {
                    id: FieldActionId::StartSwitchPcap,
                    label: "Capture .pcap...",
                    enabled: if live_switch_info.is_some() {
                        Enabled::Yes
                    } else {
                        Enabled::No("Save settings first to start packet capture.")
                    },
                });
            }

            let mut sections = vec![FormSection {
                title: "Virtual Switches",
                fields: vec![
                    FormField {
                        id: FieldId::AppSwitchSelect,
                        label: "Selected Switch",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::Select {
                            options: switch_options,
                            selected: sw_idx,
                        },
                    },
                    FormField {
                        id: FieldId::AppSwitchActions,
                        label: "Manage & SPAN Capture",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::ActionRow {
                            status: action_status,
                            actions,
                        },
                    },
                ],
            }];

            if let Some(sw) = draft.switches.get(sw_idx) {
                let mut cfg_fields = vec![
                    FormField {
                        id: FieldId::AppSwitchName,
                        label: "Switch Name",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::Text {
                            value: sw.name.clone(),
                            placeholder: "Default NAT",
                            multiline: false,
                        },
                    },
                    FormField {
                        id: FieldId::AppSwitchMode,
                        label: "Network Mode",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::Select {
                            options: StoredSwitchMode::ALL
                                .iter()
                                .map(|m| SelectOption {
                                    value: format!("{m:?}"),
                                    label: m.label().to_owned(),
                                    subtitle: None,
                                })
                                .collect(),
                            selected: StoredSwitchMode::ALL
                                .iter()
                                .position(|&m| m == sw.mode)
                                .unwrap_or(0),
                        },
                    },
                ];
                if sw.mode == StoredSwitchMode::Nat {
                    cfg_fields.push(FormField {
                        id: FieldId::AppSwitchGateway,
                        label: "Gateway IPv4 Address",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::Text {
                            value: sw.gateway_ip.clone(),
                            placeholder: "10.0.2.1",
                            multiline: false,
                        },
                    });
                    cfg_fields.push(FormField {
                        id: FieldId::AppSwitchPrefixLen,
                        label: "Subnet Prefix Length",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::IntNumber {
                            value: u32::from(sw.prefix_len),
                            min: 8,
                            max: 30,
                        },
                    });
                    cfg_fields.push(FormField {
                        id: FieldId::AppSwitchDhcpEnabled,
                        label: "Enable built-in BOOTP / DHCPv4 server",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::Checkbox {
                            checked: sw.dhcp_enabled,
                        },
                    });
                    if sw.dhcp_enabled {
                        cfg_fields.push(FormField {
                            id: FieldId::AppSwitchDhcpStart,
                            label: "DHCP Pool Start",
                            help: "",
                            enabled: Enabled::Yes,
                            kind: FieldKind::Text {
                                value: sw.dhcp_start.clone(),
                                placeholder: "10.0.2.10",
                                multiline: false,
                            },
                        });
                        cfg_fields.push(FormField {
                            id: FieldId::AppSwitchDhcpEnd,
                            label: "DHCP Pool End",
                            help: "",
                            enabled: Enabled::Yes,
                            kind: FieldKind::Text {
                                value: sw.dhcp_end.clone(),
                                placeholder: "10.0.2.200",
                                multiline: false,
                            },
                        });
                    }
                }
                sections.push(FormSection {
                    title: "Switch Configuration",
                    fields: cfg_fields,
                });

                if sw.mode == StoredSwitchMode::Nat {
                    let tftp_trimmed = sw.tftp_root.trim();
                    let tftp_status = if tftp_trimmed.is_empty() {
                        None
                    } else if Path::new(tftp_trimmed).is_dir() {
                        Some(FieldStatus {
                            tone: StatusTone::Ok,
                            text: format!("TFTP active on {}:69", sw.gateway_ip.trim()),
                        })
                    } else {
                        Some(FieldStatus {
                            tone: StatusTone::Error,
                            text: "Directory does not exist.".to_owned(),
                        })
                    };
                    let boot_file_enabled = if sw.dhcp_enabled {
                        Enabled::Yes
                    } else {
                        Enabled::No(
                            "Enable the BOOTP / DHCPv4 server above to advertise a default boot file.",
                        )
                    };
                    let nfs_trimmed = sw.nfs_root.trim();
                    let nfs_export_display = if sw.nfs_export.trim().is_empty() {
                        "/export"
                    } else {
                        sw.nfs_export.trim()
                    };
                    let nfs_status = if nfs_trimmed.is_empty() {
                        None
                    } else if Path::new(nfs_trimmed).is_dir() {
                        Some(FieldStatus {
                            tone: StatusTone::Ok,
                            text: format!(
                                "Read-only NFS v2/v3 active on {}:{}",
                                sw.gateway_ip.trim(),
                                nfs_export_display
                            ),
                        })
                    } else {
                        Some(FieldStatus {
                            tone: StatusTone::Error,
                            text: "Directory does not exist.".to_owned(),
                        })
                    };
                    let nfs_export_enabled = if nfs_trimmed.is_empty() {
                        Enabled::No(
                            "Select an NFS root directory above to configure its export path.",
                        )
                    } else {
                        Enabled::Yes
                    };
                    sections.push(FormSection {
                        title: "Netboot Services (BOOTP / TFTP / NFS)",
                        fields: vec![
                            FormField {
                                id: FieldId::AppSwitchTftpRoot,
                                label: "TFTP Root Directory",
                                help: "",
                                enabled: Enabled::Yes,
                                kind: FieldKind::PathPicker {
                                    value: sw.tftp_root.clone(),
                                    placeholder: "Disabled (leave empty to turn off TFTP)",
                                    browse_label: "Browse...",
                                    secondary_action: None,
                                    status: tftp_status,
                                },
                            },
                            FormField {
                                id: FieldId::AppSwitchBootFile,
                                label: "Default Boot Filename",
                                help: "",
                                enabled: boot_file_enabled,
                                kind: FieldKind::Text {
                                    value: sw.boot_file.clone(),
                                    placeholder: "ofwboot.xcf",
                                    multiline: false,
                                },
                            },
                            FormField {
                                id: FieldId::AppSwitchNfsRoot,
                                label: "NFS Root Directory (Read-Only)",
                                help: "",
                                enabled: Enabled::Yes,
                                kind: FieldKind::PathPicker {
                                    value: sw.nfs_root.clone(),
                                    placeholder: "Disabled (leave empty to turn off NFS)",
                                    browse_label: "Browse...",
                                    secondary_action: None,
                                    status: nfs_status,
                                },
                            },
                            FormField {
                                id: FieldId::AppSwitchNfsExport,
                                label: "NFS Export Path (Option 17)",
                                help: "",
                                enabled: nfs_export_enabled,
                                kind: FieldKind::Text {
                                    value: sw.nfs_export.clone(),
                                    placeholder: "/export",
                                    multiline: false,
                                },
                            },
                        ],
                    });
                }
            }

            if let Some(info) = live_switch_info {
                let port_desc = if info.ports.is_empty() {
                    "None".to_owned()
                } else {
                    info.ports
                        .iter()
                        .map(|p| {
                            if p.link_up {
                                p.label.clone()
                            } else {
                                format!("{} (unplugged)", p.label)
                            }
                        })
                        .collect::<Vec<_>>()
                        .join(", ")
                };
                let pcap_desc = info
                    .pcap_path
                    .as_ref()
                    .map(|p| format!(" · Capture: {}", p.display()))
                    .unwrap_or_default();
                let summary = format!(
                    "Ports: {port_desc} · Learned MACs: {} · Traffic: {} ({} frames){pcap_desc}",
                    info.fdb.len(),
                    format_bytes(info.total_bytes),
                    info.total_frames
                );
                sections.push(FormSection {
                    title: "Live Switch Telemetry",
                    fields: vec![FormField {
                        id: FieldId::AppSwitchStatus,
                        label: "Fabric State",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::ReadOnly { value: summary },
                    }],
                });
            }

            sections
        }
    }
}

/// Builds declarative form sections for the active [`SettingsCategory`].
pub fn build_settings_sections(
    draft: &VmProfile,
    category: SettingsCategory,
    is_live: bool,
    lib: &VmLibrary,
    machines: &MachineCatalog,
    devices: &DeviceCatalog,
) -> Vec<FormSection> {
    let hw_enabled = if is_live {
        Enabled::No("Power off the VM to change hardware settings.")
    } else {
        Enabled::Yes
    };
    let desc = machines.get(&draft.hardware.machine_id);
    let vm_dir = lib.vm_dir(&draft.slug);

    match category {
        SettingsCategory::General => vec![FormSection {
            title: "Identity",
            fields: vec![
                FormField {
                    id: FieldId::VmName,
                    label: "Display Name",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::Text {
                        value: draft.vm.name.clone(),
                        placeholder: "Power Macintosh G3",
                        multiline: false,
                    },
                },
                FormField {
                    id: FieldId::VmNotes,
                    label: "Notes",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::Text {
                        value: draft.vm.notes.clone(),
                        placeholder: "Optional notes...",
                        multiline: true,
                    },
                },
            ],
        }],
        SettingsCategory::System => {
            let Some(desc) = desc else {
                return vec![FormSection {
                    title: "Unknown Machine",
                    fields: vec![FormField {
                        id: FieldId::MachineBoard,
                        label: "Board ID",
                        help: "Board is not registered in the current catalog.",
                        enabled: Enabled::Yes,
                        kind: FieldKind::ReadOnly {
                            value: draft.hardware.machine_id.clone(),
                        },
                    }],
                }];
            };
            let cpu_options: Vec<SelectOption> = desc
                .cpu
                .allowed_models
                .iter()
                .map(|&m| SelectOption {
                    value: m.to_owned(),
                    label: m.to_owned(),
                    subtitle: None,
                })
                .collect();
            let cpu_sel = desc
                .cpu
                .allowed_models
                .iter()
                .position(|&m| m == draft.hardware.cpu_model)
                .unwrap_or(0);
            let dimms = normalized_dimms(&draft.hardware.dimm_mib, desc.memory.dimm_slots);
            let dimm_err = check_dimm_topology(&dimms, desc);

            let mut cpu_fields = vec![
                FormField {
                    id: FieldId::MachineBoard,
                    label: "Machine",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::ReadOnly {
                        value: format!("{} ({}, {:?})", desc.name, desc.year, desc.family),
                    },
                },
                FormField {
                    id: FieldId::CpuModel,
                    label: "Processor Model",
                    help: "",
                    enabled: hw_enabled,
                    kind: FieldKind::Select {
                        options: cpu_options,
                        selected: cpu_sel,
                    },
                },
            ];
            if let Some(clock_field) =
                cpu_clock_field(desc, draft.hardware.cpu_clock_mhz, hw_enabled)
            {
                cpu_fields.push(clock_field);
            }
            let engine_sel = usize::from(
                draft
                    .hardware
                    .cpu_engine
                    .eq_ignore_ascii_case("interpreter"),
            );
            cpu_fields.push(FormField {
                id: FieldId::CpuEngine,
                label: "Execution Engine",
                help: "",
                enabled: hw_enabled,
                kind: FieldKind::Select {
                    options: vec![
                        SelectOption {
                            value: "jit".to_owned(),
                            label: "JIT (Cranelift)".to_owned(),
                            subtitle: None,
                        },
                        SelectOption {
                            value: "interpreter".to_owned(),
                            label: "Interpreter".to_owned(),
                            subtitle: None,
                        },
                    ],
                    selected: engine_sel,
                },
            });
            let rtc_sel = usize::from(draft.hardware.rtc_clock.eq_ignore_ascii_case("local"));
            cpu_fields.push(FormField {
                id: FieldId::RtcClock,
                label: "RTC Time",
                help: "",
                enabled: hw_enabled,
                kind: FieldKind::Select {
                    options: vec![
                        SelectOption {
                            value: "utc".to_owned(),
                            label: "Host UTC".to_owned(),
                            subtitle: None,
                        },
                        SelectOption {
                            value: "local".to_owned(),
                            label: "Host Local Time".to_owned(),
                            subtitle: None,
                        },
                    ],
                    selected: rtc_sel,
                },
            });

            vec![
                FormSection {
                    title: "Motherboard & Processor",
                    fields: cpu_fields,
                },
                FormSection {
                    title: "Memory (DIMM Slots)",
                    fields: vec![FormField {
                        id: FieldId::DimmSlots,
                        label: "DIMM Modules",
                        help: "",
                        enabled: hw_enabled,
                        kind: FieldKind::DimmEditor {
                            dimms,
                            allowed_dimm_mib: desc.memory.allowed_dimm_mib.to_vec(),
                            min_total_mib: desc.memory.min_total_mib,
                            max_total_mib: desc.memory.max_total_mib,
                            error: dimm_err,
                        },
                    }],
                },
            ]
        }
        SettingsCategory::Firmware => {
            let resolved = draft.resolved_rom_path(&vm_dir);
            let rom_status =
                desc.map(|d| rom_check_to_status(validate_rom_path(resolved.as_deref(), d)));
            let nv_path = lib.nvram_path(&draft.slug);
            let pr_path = lib.pram_path(&draft.slug);

            vec![
                FormSection {
                    title: "System Firmware ROM",
                    fields: vec![FormField {
                        id: FieldId::RomPath,
                        label: "ROM Image",
                        help: "",
                        enabled: hw_enabled,
                        kind: FieldKind::PathPicker {
                            value: draft.firmware.rom_path.clone(),
                            placeholder: "Select firmware ROM image...",
                            browse_label: "Browse...",
                            secondary_action: None,
                            status: rom_status,
                        },
                    }],
                },
                FormSection {
                    title: "Battery-Backed State",
                    fields: vec![
                        managed_state_field(
                            FieldId::NvramState,
                            "NVRAM",
                            &nv_path,
                            is_live,
                            FieldActionId::ResetNvram,
                            FieldActionId::ImportNvram,
                            FieldActionId::ExportNvram,
                        ),
                        managed_state_field(
                            FieldId::PramState,
                            "PRAM",
                            &pr_path,
                            is_live,
                            FieldActionId::ResetPram,
                            FieldActionId::ImportPram,
                            FieldActionId::ExportPram,
                        ),
                    ],
                },
            ]
        }
        SettingsCategory::Display => {
            if let Some((slot, dev)) = desc.and_then(|d| onboard_video_device(d, devices)) {
                let mut video_fields = vec![FormField {
                    id: FieldId::MachineBoard,
                    label: "Graphics Controller",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::ReadOnly {
                        value: dev.name.to_owned(),
                    },
                }];
                if let Some((vram_vals, vram_def)) = enum_param_choices(dev, "vram_mib") {
                    let current = draft
                        .slot_text_param(slot.id, "vram_mib")
                        .unwrap_or(vram_def);
                    let options = vram_vals
                        .iter()
                        .map(|&v| SelectOption {
                            value: v.to_owned(),
                            label: format!("{v} MiB"),
                            subtitle: None,
                        })
                        .collect();
                    let selected = vram_vals.iter().position(|&v| v == current).unwrap_or(0);
                    video_fields.push(FormField {
                        id: FieldId::OnboardVideoVram,
                        label: "Video Memory (VRAM)",
                        help: "",
                        enabled: hw_enabled,
                        kind: FieldKind::Select { options, selected },
                    });
                }
                if let Some((mon_vals, mon_def)) = enum_param_choices(dev, "monitor") {
                    let current = draft.slot_text_param(slot.id, "monitor").unwrap_or(mon_def);
                    let options = mon_vals
                        .iter()
                        .map(|&v| SelectOption {
                            value: v.to_owned(),
                            label: MonitorPreset::from_id(v)
                                .map_or_else(|| v.to_owned(), |m| m.label().to_owned()),
                            subtitle: None,
                        })
                        .collect();
                    let selected = mon_vals.iter().position(|&v| v == current).unwrap_or(0);
                    video_fields.push(FormField {
                        id: FieldId::OnboardVideoMonitor,
                        label: "Attached Monitor",
                        help: "",
                        enabled: hw_enabled,
                        kind: FieldKind::Select { options, selected },
                    });
                }
                vec![FormSection {
                    title: "Onboard Display & Video",
                    fields: video_fields,
                }]
            } else {
                vec![FormSection {
                    title: "Onboard Display & Video",
                    fields: vec![FormField {
                        id: FieldId::MachineBoard,
                        label: "Graphics Controller",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::ReadOnly {
                            value: "No onboard video controller declared by this board.".to_owned(),
                        },
                    }],
                }]
            }
        }
        SettingsCategory::Storage => {
            let Some(desc) = desc else {
                return Vec::new();
            };
            let vm_dir = lib.vm_dir(&draft.slug);
            let slots = storage_slots(desc);
            if slots.is_empty() {
                return vec![FormSection {
                    title: "Storage Controllers",
                    fields: vec![FormField {
                        id: FieldId::MachineBoard,
                        label: "Storage Slots",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::ReadOnly {
                            value: "No internal storage slots declared by this board.".to_owned(),
                        },
                    }],
                }];
            }

            slots
                .iter()
                .enumerate()
                .map(|(idx, slot)| {
                    let slot_idx = idx as u8;
                    let attached = draft.slot_attachment(slot.id);
                    let dev_id = attached.map(|a| a.device_id.as_str());
                    let raw_img = draft.storage_image_raw(slot.id).to_owned();
                    let resolved_img = resolve_profile_path(&raw_img, &vm_dir);

                    if slot.bus == BusKind::FLOPPY {
                        let selected_kind = usize::from(dev_id == Some(FLOPPY_DRIVE_ID.0));
                        let mut fields = vec![FormField {
                            id: FieldId::StorageDevice(slot_idx),
                            label: "Device",
                            help: "",
                            enabled: hw_enabled,
                            kind: FieldKind::Select {
                                options: vec![
                                    SelectOption {
                                        value: String::new(),
                                        label: "Empty".to_owned(),
                                        subtitle: None,
                                    },
                                    SelectOption {
                                        value: FLOPPY_DRIVE_ID.0.to_owned(),
                                        label: "1.44 MB Floppy Drive".to_owned(),
                                        subtitle: None,
                                    },
                                ],
                                selected: selected_kind,
                            },
                        }];

                        if selected_kind == 1 {
                            let status = storage_image_status(resolved_img.as_deref(), "No disk");
                            let has_disk = !raw_img.trim().is_empty();
                            fields.push(FormField {
                                id: FieldId::StorageImage(slot_idx),
                                label: "Floppy Image",
                                help: "",
                                enabled: Enabled::Yes,
                                kind: FieldKind::PathPicker {
                                    value: raw_img.clone(),
                                    placeholder: "No disk — pick .img / .dsk / .flp...",
                                    browse_label: "Browse...",
                                    secondary_action: Some(if has_disk {
                                        FieldAction {
                                            id: FieldActionId::EjectDiscImage(slot_idx),
                                            label: "Eject",
                                            enabled: Enabled::Yes,
                                        }
                                    } else {
                                        FieldAction {
                                            id: FieldActionId::NewFloppyImage(slot_idx),
                                            label: "New...",
                                            enabled: Enabled::Yes,
                                        }
                                    }),
                                    status: Some(status),
                                },
                            });
                            fields.push(FormField {
                                id: FieldId::StorageReadOnly(slot_idx),
                                label: "Write-protected",
                                help: "",
                                enabled: Enabled::Yes,
                                kind: FieldKind::Checkbox {
                                    checked: draft.storage_read_only(slot.id, false),
                                },
                            });
                        }

                        return FormSection {
                            title: slot.label,
                            fields,
                        };
                    }

                    let is_scsi = slot.bus == BusKind::SCSI;
                    let (disk_id, disk_label, cd_id, cd_label) = if is_scsi {
                        (
                            SCSI_DISK_ID.0,
                            "SCSI-2 Hard Disk",
                            SCSI_CDROM_ID.0,
                            "SCSI-2 CD-ROM Drive",
                        )
                    } else {
                        (
                            ATA_DISK_ID.0,
                            "ATA-4 Hard Disk",
                            ATAPI_CDROM_ID.0,
                            "ATAPI CD-ROM Drive",
                        )
                    };
                    let selected_kind = match dev_id {
                        Some(id) if id == disk_id => 1,
                        Some(id) if id == cd_id => 2,
                        _ => 0,
                    };
                    let mut fields = vec![FormField {
                        id: FieldId::StorageDevice(slot_idx),
                        label: "Device",
                        help: "",
                        enabled: hw_enabled,
                        kind: FieldKind::Select {
                            options: vec![
                                SelectOption {
                                    value: String::new(),
                                    label: "Empty".to_owned(),
                                    subtitle: None,
                                },
                                SelectOption {
                                    value: disk_id.to_owned(),
                                    label: disk_label.to_owned(),
                                    subtitle: None,
                                },
                                SelectOption {
                                    value: cd_id.to_owned(),
                                    label: cd_label.to_owned(),
                                    subtitle: None,
                                },
                            ],
                            selected: selected_kind,
                        },
                    }];

                    if selected_kind == 1 {
                        let status =
                            storage_image_status(resolved_img.as_deref(), "Not configured");
                        fields.push(FormField {
                            id: FieldId::StorageImage(slot_idx),
                            label: "Disk Image",
                            help: "",
                            enabled: hw_enabled,
                            kind: FieldKind::PathPicker {
                                value: raw_img.clone(),
                                placeholder: "Path to raw .img disk image...",
                                browse_label: "Browse...",
                                secondary_action: Some(FieldAction {
                                    id: FieldActionId::NewDiskImage(slot_idx),
                                    label: "New...",
                                    enabled: hw_enabled,
                                }),
                                status: Some(status),
                            },
                        });
                        fields.push(FormField {
                            id: FieldId::StorageReadOnly(slot_idx),
                            label: "Read-only disk",
                            help: "",
                            enabled: hw_enabled,
                            kind: FieldKind::Checkbox {
                                checked: draft.storage_read_only(slot.id, false),
                            },
                        });
                    } else if selected_kind == 2 {
                        let status = storage_image_status(resolved_img.as_deref(), "Empty tray");
                        fields.push(FormField {
                            id: FieldId::StorageImage(slot_idx),
                            label: "Disc Image",
                            help: "",
                            enabled: Enabled::Yes,
                            kind: FieldKind::PathPicker {
                                value: raw_img.clone(),
                                placeholder: "Empty tray — pick .iso / .toast / raw .dmg...",
                                browse_label: "Browse...",
                                secondary_action: Some(FieldAction {
                                    id: FieldActionId::EjectDiscImage(slot_idx),
                                    label: "Eject",
                                    enabled: if raw_img.trim().is_empty() {
                                        Enabled::No("Tray is already empty.")
                                    } else {
                                        Enabled::Yes
                                    },
                                }),
                                status: Some(status),
                            },
                        });
                    }

                    FormSection {
                        title: slot.label,
                        fields,
                    }
                })
                .collect()
        }
        SettingsCategory::Network => {
            let switches = &lib.prefs().switches;
            let mut options = Vec::with_capacity(switches.len() + 1);
            options.push(SelectOption {
                value: String::new(),
                label: "Not Connected".to_owned(),
                subtitle: Some("Unplugged".to_owned()),
            });
            for sw in switches {
                options.push(SelectOption {
                    value: sw.id.clone(),
                    label: sw.name.clone(),
                    subtitle: Some(sw.subtitle()),
                });
            }
            let selected = match draft.devices.ethernet.switch_id.as_deref() {
                None => 0,
                Some(sw_id) => switches
                    .iter()
                    .position(|s| s.id == sw_id)
                    .map_or(0, |idx| idx + 1),
            };
            let link_enabled = if draft.devices.ethernet.switch_id.is_some() {
                Enabled::Yes
            } else {
                Enabled::No("Attach to a virtual switch first.")
            };

            vec![FormSection {
                title: "Built-in Ethernet (BMAC 10Base-T)",
                fields: vec![
                    FormField {
                        id: FieldId::EthSwitch,
                        label: "Virtual Switch",
                        help: if is_live {
                            "Can be switched live without rebooting the VM."
                        } else {
                            ""
                        },
                        enabled: Enabled::Yes,
                        kind: FieldKind::Select { options, selected },
                    },
                    FormField {
                        id: FieldId::EthConnected,
                        label: "Link connected (Ethernet cable plugged in)",
                        help: "",
                        enabled: link_enabled,
                        kind: FieldKind::Checkbox {
                            checked: draft.devices.ethernet.connected,
                        },
                    },
                    FormField {
                        id: FieldId::EthMac,
                        label: "Station MAC Address",
                        help: "",
                        enabled: hw_enabled,
                        kind: FieldKind::Text {
                            value: draft.devices.ethernet.mac_address.clone(),
                            placeholder: "00:05:02:XX:XX:XX",
                            multiline: false,
                        },
                    },
                    FormField {
                        id: FieldId::EthActions,
                        label: "Hardware Address",
                        help: "",
                        enabled: Enabled::Yes,
                        kind: FieldKind::ActionRow {
                            status: "Apple OUI (00:05:02) unicast address".to_owned(),
                            actions: vec![FieldAction {
                                id: FieldActionId::GenerateMacAddress,
                                label: "Generate Random MAC",
                                enabled: hw_enabled,
                            }],
                        },
                    },
                ],
            }]
        }
        SettingsCategory::Devices => {
            let mut fields = vec![FormField {
                id: FieldId::SerialABackend,
                label: "Serial Port A (SCC / ttya)",
                help: "",
                enabled: hw_enabled,
                kind: FieldKind::Select {
                    options: SerialBackendKind::ALL
                        .iter()
                        .map(|k| SelectOption {
                            value: format!("{k:?}"),
                            label: k.label().to_owned(),
                            subtitle: None,
                        })
                        .collect(),
                    selected: SerialBackendKind::ALL
                        .iter()
                        .position(|&k| k == draft.devices.serial_a.backend)
                        .unwrap_or(1),
                },
            }];
            if draft.devices.serial_a.backend == SerialBackendKind::Tcp {
                fields.push(FormField {
                    id: FieldId::SerialATcpPort,
                    label: "TCP Port (127.0.0.1)",
                    help: "",
                    enabled: hw_enabled,
                    kind: FieldKind::IntNumber {
                        value: u32::from(draft.devices.serial_a.tcp_port),
                        min: 1024,
                        max: 65535,
                    },
                });
            }
            if draft.devices.serial_a.backend == SerialBackendKind::File {
                fields.push(FormField {
                    id: FieldId::SerialALogPath,
                    label: "Log File Path",
                    help: "",
                    enabled: hw_enabled,
                    kind: FieldKind::PathPicker {
                        value: draft.devices.serial_a.log_path.clone(),
                        placeholder: "(default: serial-a.log in VM folder)",
                        browse_label: "Browse...",
                        secondary_action: None,
                        status: None,
                    },
                });
            }
            vec![FormSection {
                title: "Serial Ports",
                fields,
            }]
        }
        SettingsCategory::ExpansionSlots => {
            let Some(desc) = desc else {
                return Vec::new();
            };
            expansion_slots(desc)
                .into_iter()
                .enumerate()
                .map(|(slot_idx, slot)| {
                    let compat = devices.compatible_for_slot(slot.bus, slot.allowed_categories);
                    let attached = draft.slot_attachment(slot.id);
                    let mut options = vec![SelectOption {
                        value: String::new(),
                        label: "Empty".to_owned(),
                        subtitle: None,
                    }];
                    for dev in &compat {
                        options.push(SelectOption {
                            value: dev.id.0.to_owned(),
                            label: dev.name.to_owned(),
                            subtitle: None,
                        });
                    }
                    let selected_dev = attached.and_then(|att| {
                        compat
                            .iter()
                            .position(|d| d.id.0 == att.device_id)
                            .map(|pos| (pos + 1, compat[pos]))
                    });
                    let selected = selected_dev.map_or(0, |(idx, _)| idx);
                    let slot_enabled = if !hw_enabled.is_enabled() {
                        hw_enabled
                    } else if compat.is_empty() {
                        Enabled::No("No compatible expansion cards registered.")
                    } else {
                        Enabled::Yes
                    };
                    let mut fields = vec![FormField {
                        id: FieldId::ExpansionDevice(slot_idx as u8),
                        label: "Installed Card",
                        help: "",
                        enabled: slot_enabled,
                        kind: FieldKind::Select { options, selected },
                    }];
                    if let Some((_, dev)) = selected_dev {
                        for (param_idx, param) in dev.params.iter().enumerate() {
                            let stored = attached.and_then(|a| a.params.get(param.key));
                            let field_id = FieldId::ExpansionParam(slot_idx as u8, param_idx as u8);
                            let kind = match param.kind {
                                ParamKind::Bool => {
                                    let def =
                                        matches!(param.default, Some(ParamDefault::Bool(true)));
                                    let checked = match stored {
                                        Some(crate::core::store::StoredParamValue::Bool(b)) => *b,
                                        _ => def,
                                    };
                                    FieldKind::Checkbox { checked }
                                }
                                ParamKind::Int { min, max } => {
                                    let def = match param.default {
                                        Some(ParamDefault::Int(i)) => i,
                                        _ => min,
                                    };
                                    let val = match stored {
                                        Some(crate::core::store::StoredParamValue::Int(i)) => *i,
                                        _ => def,
                                    };
                                    FieldKind::IntNumber {
                                        value: val.clamp(min, max).max(0) as u32,
                                        min: min.max(0) as u32,
                                        max: max.clamp(0, i64::from(u32::MAX)) as u32,
                                    }
                                }
                                ParamKind::Enum(values) => {
                                    let def = match param.default {
                                        Some(ParamDefault::Str(s)) => s,
                                        _ => values.first().copied().unwrap_or(""),
                                    };
                                    let cur = match stored {
                                        Some(crate::core::store::StoredParamValue::Text(s)) => {
                                            s.as_str()
                                        }
                                        _ => def,
                                    };
                                    let opts = values
                                        .iter()
                                        .map(|&v| SelectOption {
                                            value: v.to_owned(),
                                            label: v.to_owned(),
                                            subtitle: None,
                                        })
                                        .collect();
                                    let sel = values.iter().position(|&v| v == cur).unwrap_or(0);
                                    FieldKind::Select {
                                        options: opts,
                                        selected: sel,
                                    }
                                }
                                ParamKind::String => {
                                    let def = match param.default {
                                        Some(ParamDefault::Str(s)) => s,
                                        _ => "",
                                    };
                                    let cur = match stored {
                                        Some(crate::core::store::StoredParamValue::Text(s)) => {
                                            s.clone()
                                        }
                                        _ => def.to_owned(),
                                    };
                                    FieldKind::Text {
                                        value: cur,
                                        placeholder: "",
                                        multiline: false,
                                    }
                                }
                                ParamKind::Path => {
                                    let cur = match stored {
                                        Some(crate::core::store::StoredParamValue::Text(s)) => {
                                            s.clone()
                                        }
                                        _ => String::new(),
                                    };
                                    FieldKind::PathPicker {
                                        value: cur,
                                        placeholder: "Select file...",
                                        browse_label: "Browse...",
                                        secondary_action: None,
                                        status: None,
                                    }
                                }
                            };
                            fields.push(FormField {
                                id: field_id,
                                label: param.label,
                                help: "",
                                enabled: hw_enabled,
                                kind,
                            });
                        }
                    }
                    FormSection {
                        title: slot.label,
                        fields,
                    }
                })
                .collect()
        }
        SettingsCategory::Debug => vec![FormSection {
            title: "Execution & Remote Debugging",
            fields: vec![
                FormField {
                    id: FieldId::FastIdle,
                    label: "Fast-forward idle periods",
                    help: "",
                    enabled: hw_enabled,
                    kind: FieldKind::Checkbox {
                        checked: draft.debug.fast_idle,
                    },
                },
                FormField {
                    id: FieldId::GdbPort,
                    label: "GDB Server TCP Port",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::IntNumber {
                        value: u32::from(draft.debug.gdb_port),
                        min: 1024,
                        max: 65535,
                    },
                },
            ],
        }],
    }
}

/// Builds declarative form sections for one step of the New Machine wizard.
pub fn build_wizard_sections(draft: &WizardDraft, machines: &MachineCatalog) -> Vec<FormSection> {
    let list: Vec<&MachineDescriptor> = machines.iter().collect();
    let desc = machines.get(&draft.profile.hardware.machine_id);

    match draft.step {
        WizardStep::Machine => {
            let options: Vec<SelectOption> = list
                .iter()
                .map(|d| SelectOption {
                    value: d.id.0.to_owned(),
                    label: d.name.to_owned(),
                    subtitle: Some(format!(
                        "{} · {:?} · {}–{} MiB RAM ({} slots)",
                        d.year,
                        d.family,
                        d.memory.min_total_mib,
                        d.memory.max_total_mib,
                        d.memory.dimm_slots
                    )),
                })
                .collect();
            let selected = list
                .iter()
                .position(|d| d.id.0 == draft.profile.hardware.machine_id)
                .unwrap_or(0);
            vec![FormSection {
                title: "Choose Motherboard",
                fields: vec![FormField {
                    id: FieldId::MachineBoard,
                    label: "Machine Model",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::Select { options, selected },
                }],
            }]
        }
        WizardStep::Hardware => {
            let Some(desc) = desc else {
                return Vec::new();
            };
            let cpu_options = desc
                .cpu
                .allowed_models
                .iter()
                .map(|&m| SelectOption {
                    value: m.to_owned(),
                    label: m.to_owned(),
                    subtitle: None,
                })
                .collect();
            let cpu_sel = desc
                .cpu
                .allowed_models
                .iter()
                .position(|&m| m == draft.profile.hardware.cpu_model)
                .unwrap_or(0);
            let dimms = normalized_dimms(&draft.profile.hardware.dimm_mib, desc.memory.dimm_slots);
            let dimm_err = check_dimm_topology(&dimms, desc);
            let mut fields = vec![FormField {
                id: FieldId::CpuModel,
                label: "Processor Model",
                help: "",
                enabled: Enabled::Yes,
                kind: FieldKind::Select {
                    options: cpu_options,
                    selected: cpu_sel,
                },
            }];
            if let Some(clock_field) =
                cpu_clock_field(desc, draft.profile.hardware.cpu_clock_mhz, Enabled::Yes)
            {
                fields.push(clock_field);
            }
            fields.push(FormField {
                id: FieldId::DimmSlots,
                label: "DIMM Modules",
                help: "",
                enabled: Enabled::Yes,
                kind: FieldKind::DimmEditor {
                    dimms,
                    allowed_dimm_mib: desc.memory.allowed_dimm_mib.to_vec(),
                    min_total_mib: desc.memory.min_total_mib,
                    max_total_mib: desc.memory.max_total_mib,
                    error: dimm_err,
                },
            });
            vec![FormSection {
                title: "Processor & Memory",
                fields,
            }]
        }
        WizardStep::Firmware => {
            let trimmed = draft.profile.firmware.rom_path.trim();
            let rom_path = (!trimmed.is_empty()).then(|| Path::new(trimmed));
            let status = desc.map(|d| rom_check_to_status(validate_rom_path(rom_path, d)));
            vec![FormSection {
                title: "System Firmware ROM",
                fields: vec![FormField {
                    id: FieldId::RomPath,
                    label: "ROM File",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::PathPicker {
                        value: draft.profile.firmware.rom_path.clone(),
                        placeholder: "Path to firmware ROM image...",
                        browse_label: "Browse...",
                        secondary_action: None,
                        status,
                    },
                }],
            }]
        }
        WizardStep::Identity => vec![FormSection {
            title: "Name & Summary",
            fields: vec![
                FormField {
                    id: FieldId::VmName,
                    label: "Virtual Machine Name",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::Text {
                        value: draft.profile.vm.name.clone(),
                        placeholder: "Beige G3 — Mac OS 9.2.2",
                        multiline: false,
                    },
                },
                FormField {
                    id: FieldId::VmNotes,
                    label: "Notes (optional)",
                    help: "",
                    enabled: Enabled::Yes,
                    kind: FieldKind::Text {
                        value: draft.profile.vm.notes.clone(),
                        placeholder: "Optional notes...",
                        multiline: true,
                    },
                },
            ],
        }],
    }
}

fn managed_state_field(
    id: FieldId,
    label: &'static str,
    path: &Path,
    is_live: bool,
    reset_id: FieldActionId,
    import_id: FieldActionId,
    export_id: FieldActionId,
) -> FormField {
    let exists = path.is_file();
    let status = match fs::metadata(path) {
        Ok(m) => format!("Present ({})", format_bytes(m.len())),
        Err(_) => "Clean (created on first power-off)".to_owned(),
    };
    FormField {
        id,
        label,
        help: "",
        enabled: Enabled::Yes,
        kind: FieldKind::ActionRow {
            status,
            actions: vec![
                FieldAction {
                    id: reset_id,
                    label: "Reset",
                    enabled: if is_live {
                        Enabled::No("Power off the VM first.")
                    } else if !exists {
                        Enabled::No("Already at factory blank state.")
                    } else {
                        Enabled::Yes
                    },
                },
                FieldAction {
                    id: import_id,
                    label: "Import...",
                    enabled: if is_live {
                        Enabled::No("Power off the VM first.")
                    } else {
                        Enabled::Yes
                    },
                },
                FieldAction {
                    id: export_id,
                    label: "Export...",
                    enabled: if exists {
                        Enabled::Yes
                    } else {
                        Enabled::No("No saved file exists yet.")
                    },
                },
            ],
        },
    }
}

fn normalized_dimms(raw: &[u32], slots: usize) -> Vec<u32> {
    let mut out = raw.to_vec();
    out.resize(slots, 0);
    out
}

fn check_dimm_topology(dimms: &[u32], desc: &MachineDescriptor) -> Option<String> {
    let total: u32 = dimms.iter().copied().sum();
    if total < desc.memory.min_total_mib {
        return Some(format!(
            "Total RAM ({total} MiB) is below board minimum ({} MiB).",
            desc.memory.min_total_mib
        ));
    }
    if total > desc.memory.max_total_mib {
        return Some(format!(
            "Total RAM ({total} MiB) exceeds board maximum ({} MiB).",
            desc.memory.max_total_mib
        ));
    }
    for (i, &mib) in dimms.iter().enumerate() {
        if !desc.memory.allowed_dimm_mib.contains(&mib) {
            return Some(format!(
                "Slot {i} size ({mib} MiB) is not supported by this board."
            ));
        }
    }
    None
}

/// Mutable draft held while the `New Disk Image` modal dialog is open.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NewDiskDraft {
    pub slot: u8,
    pub slot_label: String,
    pub path: String,
    pub size_mib: u32,
}

/// Builds declarative form sections for the `New Disk Image` modal dialog.
pub fn build_new_disk_sections(draft: &NewDiskDraft) -> Vec<FormSection> {
    vec![FormSection {
        title: "New Raw Disk Image",
        fields: vec![
            FormField {
                id: FieldId::NewDiskPath,
                label: "Image Path",
                help: "",
                enabled: Enabled::Yes,
                kind: FieldKind::PathPicker {
                    value: draft.path.clone(),
                    placeholder: "Path for new .img disk image...",
                    browse_label: "Browse...",
                    secondary_action: None,
                    status: None,
                },
            },
            FormField {
                id: FieldId::NewDiskSizeMib,
                label: "Size (MiB)",
                help: "",
                enabled: Enabled::Yes,
                kind: FieldKind::IntNumber {
                    value: draft.size_mib,
                    min: 1,
                    max: 131_072,
                },
            },
        ],
    }]
}

/// Validates the `New Disk Image` draft and formats its footer status message.
pub fn validate_new_disk_draft(draft: &NewDiskDraft) -> FormValidation {
    let trimmed = draft.path.trim();
    if trimmed.is_empty() {
        return FormValidation {
            can_submit: false,
            tone: StatusTone::Error,
            message: "Choose a destination path for the new disk image.".to_owned(),
        };
    }
    if draft.size_mib == 0 || draft.size_mib > 131_072 {
        return FormValidation {
            can_submit: false,
            tone: StatusTone::Error,
            message: "Disk size must be between 1 MiB and 131072 MiB (128 GiB).".to_owned(),
        };
    }
    let size_bytes = u64::from(draft.size_mib) * 1024 * 1024;
    FormValidation {
        can_submit: true,
        tone: StatusTone::Ok,
        message: format!(
            "Sparse raw image ({}) for {}.",
            format_bytes(size_bytes),
            draft.slot_label
        ),
    }
}

/// Returns all internal storage slots (`FLOPPY`, `IDE`, and `SCSI`) declared by `desc` in board order.
pub fn storage_slots(desc: &MachineDescriptor) -> Vec<&'static SlotDescriptor> {
    desc.slots
        .iter()
        .filter(|s| s.bus == BusKind::FLOPPY || s.bus == BusKind::IDE || s.bus == BusKind::SCSI)
        .collect()
}

/// Returns all expansion and personality slots shown in `VM Settings -> Expansion Slots`.
pub fn expansion_slots(desc: &MachineDescriptor) -> Vec<&'static SlotDescriptor> {
    desc.slots
        .iter()
        .filter(|s| {
            s.bus != BusKind::FLOPPY
                && s.bus != BusKind::IDE
                && s.bus != BusKind::SCSI
                && s.bus != BusKind::ONBOARD
        })
        .collect()
}

fn cpu_clock_field(
    desc: &MachineDescriptor,
    current_mhz: Option<u32>,
    enabled: Enabled,
) -> Option<FormField> {
    if desc.cpu.allowed_clocks.is_empty() {
        return None;
    }
    let mhz = current_mhz.unwrap_or(desc.cpu.default_clock_mhz);
    let options = desc
        .cpu
        .allowed_clocks
        .iter()
        .map(|opt| SelectOption {
            value: opt.mhz.to_string(),
            label: opt.label.to_owned(),
            subtitle: None,
        })
        .collect();
    let selected = desc
        .cpu
        .allowed_clocks
        .iter()
        .position(|opt| opt.mhz == mhz)
        .unwrap_or(0);
    Some(FormField {
        id: FieldId::CpuClockMhz,
        label: "Processor Speed",
        help: "",
        enabled,
        kind: FieldKind::Select { options, selected },
    })
}

/// Returns the board's onboard video slot and its primary compatible video device, if any.
pub fn onboard_video_device(
    desc: &MachineDescriptor,
    devices: &DeviceCatalog,
) -> Option<(&'static SlotDescriptor, &'static DeviceDescriptor)> {
    let slot = desc.slots.iter().find(|s| {
        s.bus == BusKind::ONBOARD && s.allowed_categories.contains(&DeviceCategory::Video)
    })?;
    let dev = devices
        .compatible_for_slot(slot.bus, slot.allowed_categories)
        .into_iter()
        .next()?;
    Some((slot, dev))
}

/// Extracts allowed enum choices and default value for a `ParamKind::Enum` device parameter.
pub fn enum_param_choices(
    dev: &'static DeviceDescriptor,
    key: &str,
) -> Option<(&'static [&'static str], &'static str)> {
    let param = dev.params.iter().find(|p| p.key == key)?;
    let ParamKind::Enum(values) = param.kind else {
        return None;
    };
    let default = match param.default {
        Some(ParamDefault::Str(s)) => s,
        _ => values.first().copied().unwrap_or(""),
    };
    Some((values, default))
}

fn storage_image_status(path: Option<&Path>, empty_label: &str) -> FieldStatus {
    let Some(p) = path else {
        return FieldStatus {
            tone: StatusTone::Neutral,
            text: empty_label.to_owned(),
        };
    };
    match fs::metadata(p) {
        Ok(m) if m.is_file() => FieldStatus {
            tone: StatusTone::Ok,
            text: format!("Ready ({})", format_bytes(m.len())),
        },
        Ok(_) => FieldStatus {
            tone: StatusTone::Error,
            text: "Selected path is not a file.".to_owned(),
        },
        Err(_) => FieldStatus {
            tone: StatusTone::Error,
            text: "Image file not found.".to_owned(),
        },
    }
}

fn rom_check_to_status(check: RomCheck) -> FieldStatus {
    match check {
        RomCheck::Valid { size_bytes } => FieldStatus {
            tone: StatusTone::Ok,
            text: format!("Ready ({})", format_bytes(size_bytes as u64)),
        },
        RomCheck::OptionalEmpty => FieldStatus {
            tone: StatusTone::Neutral,
            text: "No ROM selected (optional for this board).".to_owned(),
        },
        RomCheck::MissingRequired => FieldStatus {
            tone: StatusTone::Warn,
            text: "No ROM selected yet — configure before powering on.".to_owned(),
        },
        RomCheck::Error(msg) => FieldStatus {
            tone: StatusTone::Error,
            text: msg,
        },
    }
}
