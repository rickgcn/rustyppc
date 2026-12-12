//! Persistent VM library store (`library.toml`, grouped `machine.toml`, NVRAM/PRAM, and snapshots).
//!
//! All metadata files are written atomically via temporary sibling files and `rename` so an abrupt
//! process exit never leaves half-written configuration or manifest files behind.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::{self, BufWriter};
use std::net::Ipv4Addr;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use rustyppc_debug::trace::{TraceFilter, TraceLevel, TraceSubsystem};
use rustyppc_machine::catalog::device::{BusKind, DeviceDescriptor, ParamDefault, ParamValue};
use rustyppc_machine::catalog::machine::{MachineDescriptor, MemoryTopology};
use rustyppc_machine::catalog::personality::WHISPER_AUDIO_CARD_ID;
use rustyppc_machine::catalog::storage::{
    ATA_DISK_ID, ATAPI_CDROM_ID, FLOPPY_DRIVE_ID, SCSI_CDROM_ID, SCSI_DISK_ID,
};
use rustyppc_machine::spec::{CURRENT_SCHEMA_VERSION, CpuEngine, MachineSpec, SlotAttachment};
use rustyppc_vmm::net::nat::{
    DEFAULT_DHCP_END, DEFAULT_DHCP_START, DEFAULT_GATEWAY_IP, DEFAULT_GATEWAY_MAC,
    DEFAULT_PREFIX_LEN, NatConfig, NetbootConfig,
};
use rustyppc_vmm::net::nfs::vfs::{
    DEFAULT_NFS_EXPORT_PATH, validate_nfs_export_path, validate_nfs_root,
};
use rustyppc_vmm::net::switch::{SwitchConfig, SwitchMode};
use rustyppc_vmm::net::tftp::validate_tftp_root;
use rustyppc_vmm::rtc::RtcClockMode;
use serde::{Deserialize, Serialize};

use crate::core::dock::DockLayoutState;

const LIBRARY_SCHEMA_VERSION: u32 = 1;
const PROFILE_SCHEMA_VERSION: u32 = 1;
const SNAPSHOT_INDEX_SCHEMA_VERSION: u32 = 1;

/// Built-in default NAT switch identifier pre-populated in fresh libraries.
pub const DEFAULT_NAT_SWITCH_ID: &str = "default-nat";
/// Built-in isolated VM-to-VM switch identifier pre-populated in fresh libraries.
pub const INTERNAL_LAN_SWITCH_ID: &str = "internal-lan";

static MAC_ENTROPY_COUNTER: AtomicU64 = AtomicU64::new(1);

/// UI color theme preference persisted in `library.toml`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ThemeMode {
    #[default]
    System,
    Light,
    Dark,
}

impl ThemeMode {
    pub const ALL: [Self; 3] = [Self::System, Self::Light, Self::Dark];

    pub const fn label(self) -> &'static str {
        match self {
            Self::System => "Follow System",
            Self::Light => "Light",
            Self::Dark => "Dark",
        }
    }
}

/// Guest display viewport scaling mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ScaleMode {
    #[default]
    Fit,
    Actual,
    Double,
    Stretch,
}

impl ScaleMode {
    pub const ALL: [Self; 4] = [Self::Fit, Self::Actual, Self::Double, Self::Stretch];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Fit => "Fit to Window",
            Self::Actual => "Actual Size (1x)",
            Self::Double => "Double Size (2x)",
            Self::Stretch => "Stretch",
        }
    }
}

/// Texture sampling filter for guest display blitting.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FilterMode {
    #[default]
    Linear,
    Nearest,
}

impl FilterMode {
    pub const ALL: [Self; 2] = [Self::Linear, Self::Nearest];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Linear => "Smooth (Linear)",
            Self::Nearest => "Sharp (Nearest)",
        }
    }
}

/// Host backend attached to a guest serial port (`Z85C30 SCC`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SerialBackendKind {
    None,
    #[default]
    Console,
    Tcp,
    File,
}

impl SerialBackendKind {
    pub const ALL: [Self; 4] = [Self::None, Self::Console, Self::Tcp, Self::File];

    pub const fn label(self) -> &'static str {
        match self {
            Self::None => "Disconnected",
            Self::Console => "Built-in Console Window",
            Self::Tcp => "TCP Server (Localhost)",
            Self::File => "Log to File",
        }
    }
}

/// Saved window geometry persisted in `library.toml`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct WindowGeometry {
    pub x: i32,
    pub y: i32,
    pub width: u32,
    pub height: u32,
    pub maximized: bool,
}

/// Operating mode of a persisted virtual switch in `library.toml`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StoredSwitchMode {
    #[default]
    Nat,
    Internal,
}

impl StoredSwitchMode {
    pub const ALL: [Self; 2] = [Self::Nat, Self::Internal];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Nat => "NAT (Shared Internet)",
            Self::Internal => "Internal (VM-to-VM Only)",
        }
    }
}

/// Persisted virtual switch entry under `[[switches]]` in `library.toml`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct StoredVirtualSwitch {
    pub id: String,
    pub name: String,
    pub mode: StoredSwitchMode,
    pub gateway_ip: String,
    pub prefix_len: u8,
    pub dhcp_enabled: bool,
    pub dhcp_start: String,
    pub dhcp_end: String,
    pub tftp_root: String,
    pub boot_file: String,
    pub nfs_root: String,
    pub nfs_export: String,
}

impl Default for StoredVirtualSwitch {
    fn default() -> Self {
        Self {
            id: DEFAULT_NAT_SWITCH_ID.to_owned(),
            name: "Default NAT".to_owned(),
            mode: StoredSwitchMode::Nat,
            gateway_ip: Ipv4Addr::from(DEFAULT_GATEWAY_IP).to_string(),
            prefix_len: DEFAULT_PREFIX_LEN,
            dhcp_enabled: true,
            dhcp_start: Ipv4Addr::from(DEFAULT_DHCP_START).to_string(),
            dhcp_end: Ipv4Addr::from(DEFAULT_DHCP_END).to_string(),
            tftp_root: String::new(),
            boot_file: String::new(),
            nfs_root: String::new(),
            nfs_export: DEFAULT_NFS_EXPORT_PATH.to_owned(),
        }
    }
}

impl StoredVirtualSwitch {
    /// Validates and lowers this persisted entry into a VMM [`SwitchConfig`].
    pub fn to_switch_config(&self) -> Result<SwitchConfig, String> {
        let name = self.name.trim();
        if name.is_empty() {
            return Err("Switch name cannot be empty.".to_owned());
        }
        match self.mode {
            StoredSwitchMode::Internal => Ok(SwitchConfig::internal(name)),
            StoredSwitchMode::Nat => {
                let gw = parse_ipv4(&self.gateway_ip)
                    .map_err(|e| format!("Switch '{name}': invalid gateway IP ({e})."))?;
                if !(8..=30).contains(&self.prefix_len) {
                    return Err(format!(
                        "Switch '{name}': prefix length {} must be in 8..=30.",
                        self.prefix_len
                    ));
                }
                let gw_u32 = u32::from_be_bytes(gw);
                let mask = u32::MAX << (32 - self.prefix_len);
                let net = gw_u32 & mask;
                let bcast = net | !mask;
                if gw_u32 == net || gw_u32 == bcast || gw[0] == 0 || gw[0] >= 224 {
                    return Err(format!(
                        "Switch '{name}': gateway IP '{}' is not a valid unicast host in /{}.",
                        self.gateway_ip.trim(),
                        self.prefix_len
                    ));
                }

                let (dhcp_start, dhcp_end) = if self.dhcp_enabled {
                    let start = parse_ipv4(&self.dhcp_start)
                        .map_err(|e| format!("Switch '{name}': invalid DHCP start IP ({e})."))?;
                    let end = parse_ipv4(&self.dhcp_end)
                        .map_err(|e| format!("Switch '{name}': invalid DHCP end IP ({e})."))?;
                    let s_u32 = u32::from_be_bytes(start);
                    let e_u32 = u32::from_be_bytes(end);
                    if (s_u32 & mask) != net || (e_u32 & mask) != net {
                        return Err(format!(
                            "Switch '{name}': DHCP range must lie within the gateway /{0} subnet.",
                            self.prefix_len
                        ));
                    }
                    if s_u32 <= net || e_u32 >= bcast || s_u32 > e_u32 {
                        return Err(format!(
                            "Switch '{name}': invalid DHCP lease range ({} - {}).",
                            self.dhcp_start.trim(),
                            self.dhcp_end.trim()
                        ));
                    }
                    if s_u32 <= gw_u32 && gw_u32 <= e_u32 {
                        return Err(format!(
                            "Switch '{name}': DHCP lease range must not overlap gateway IP."
                        ));
                    }
                    (start, end)
                } else {
                    (
                        parse_ipv4(&self.dhcp_start).unwrap_or(DEFAULT_DHCP_START),
                        parse_ipv4(&self.dhcp_end).unwrap_or(DEFAULT_DHCP_END),
                    )
                };

                let tftp_trimmed = self.tftp_root.trim();
                let tftp_root = if tftp_trimmed.is_empty() {
                    None
                } else {
                    let path = PathBuf::from(tftp_trimmed);
                    validate_tftp_root(&path).map_err(|e| format!("Switch '{name}': {e}"))?;
                    Some(path)
                };

                let boot_trimmed = self.boot_file.trim();
                if boot_trimmed.len() > 127 {
                    return Err(format!(
                        "Switch '{name}': boot filename must be 127 bytes or fewer."
                    ));
                }
                let boot_file = if boot_trimmed.is_empty() {
                    None
                } else {
                    Some(boot_trimmed.to_owned())
                };

                let nfs_trimmed = self.nfs_root.trim();
                let (nfs_root, nfs_export_path) = if nfs_trimmed.is_empty() {
                    (None, None)
                } else {
                    let path = PathBuf::from(nfs_trimmed);
                    validate_nfs_root(&path).map_err(|e| format!("Switch '{name}': {e}"))?;
                    let export = validate_nfs_export_path(&self.nfs_export)
                        .map_err(|e| format!("Switch '{name}': {e}"))?;
                    (Some(path), Some(export))
                };

                let gateway_mac = if self.id == DEFAULT_NAT_SWITCH_ID {
                    DEFAULT_GATEWAY_MAC
                } else {
                    gateway_mac_for_switch_id(&self.id)
                };

                Ok(SwitchConfig {
                    name: name.to_owned(),
                    mode: SwitchMode::Nat(NatConfig {
                        gateway_mac,
                        gateway_ip: gw,
                        prefix_len: self.prefix_len,
                        dhcp_enabled: self.dhcp_enabled,
                        dhcp_range_start: dhcp_start,
                        dhcp_range_end: dhcp_end,
                        netboot: NetbootConfig {
                            tftp_root,
                            boot_file,
                            nfs_root,
                            nfs_export_path,
                        },
                    }),
                })
            }
        }
    }

    /// Short human-readable mode and subnet subtitle for dropdowns and summary cards.
    pub fn subtitle(&self) -> String {
        match self.mode {
            StoredSwitchMode::Nat => {
                format!("NAT · {}/{}", self.gateway_ip.trim(), self.prefix_len)
            }
            StoredSwitchMode::Internal => "Internal · L2 only".to_owned(),
        }
    }
}

/// Pre-populated virtual switches installed in every fresh library.
pub fn default_virtual_switches() -> Vec<StoredVirtualSwitch> {
    vec![
        StoredVirtualSwitch::default(),
        StoredVirtualSwitch {
            id: INTERNAL_LAN_SWITCH_ID.to_owned(),
            name: "Internal LAN".to_owned(),
            mode: StoredSwitchMode::Internal,
            gateway_ip: "10.0.3.1".to_owned(),
            prefix_len: 24,
            dhcp_enabled: false,
            dhcp_start: "10.0.3.10".to_owned(),
            dhcp_end: "10.0.3.200".to_owned(),
            tftp_root: String::new(),
            boot_file: String::new(),
            nfs_root: String::new(),
            nfs_export: DEFAULT_NFS_EXPORT_PATH.to_owned(),
        },
    ]
}

/// Global desktop preferences persisted at `<library_root>/library.toml`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct LibraryPrefs {
    pub schema_version: u32,
    pub theme: ThemeMode,
    pub scale_mode: ScaleMode,
    pub filter_mode: FilterMode,
    pub last_selected_vm: Option<String>,
    pub recent_rom_dir: Option<String>,
    pub main_window: Option<WindowGeometry>,
    pub dock: DockLayoutState,
    pub switches: Vec<StoredVirtualSwitch>,
}

impl Default for LibraryPrefs {
    fn default() -> Self {
        Self {
            schema_version: LIBRARY_SCHEMA_VERSION,
            theme: ThemeMode::System,
            scale_mode: ScaleMode::Fit,
            filter_mode: FilterMode::Linear,
            last_selected_vm: None,
            recent_rom_dir: None,
            main_window: None,
            dock: DockLayoutState::default(),
            switches: default_virtual_switches(),
        }
    }
}

/// `[vm]` identity section of `machine.toml`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct VmIdentitySection {
    pub name: String,
    pub notes: String,
    pub created_at_unix: u64,
}

impl Default for VmIdentitySection {
    fn default() -> Self {
        Self {
            name: "Untitled Mac".to_owned(),
            notes: String::new(),
            created_at_unix: now_unix_secs(),
        }
    }
}

/// TOML-serializable parameter value matching [`ParamValue`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum StoredParamValue {
    Bool(bool),
    Int(i64),
    Text(String),
}

impl StoredParamValue {
    pub fn to_param_value(&self) -> ParamValue {
        match self {
            Self::Bool(v) => ParamValue::Bool(*v),
            Self::Int(v) => ParamValue::Int(*v),
            Self::Text(v) => ParamValue::String(v.clone()),
        }
    }
}

/// TOML-serializable expansion slot attachment matching [`SlotAttachment`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StoredSlotAttachment {
    pub slot_id: String,
    pub device_id: String,
    #[serde(default)]
    pub params: BTreeMap<String, StoredParamValue>,
}

impl StoredSlotAttachment {
    pub fn to_slot_attachment(&self) -> SlotAttachment {
        let mut att = SlotAttachment::new(self.slot_id.clone(), self.device_id.clone());
        for (k, v) in &self.params {
            att.params.insert(k.clone(), v.to_param_value());
        }
        att
    }
}

/// `[hardware]` section of `machine.toml`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct HardwareSection {
    pub machine_id: String,
    pub cpu_model: String,
    pub cpu_clock_mhz: Option<u32>,
    pub cpu_engine: String,
    pub rtc_clock: String,
    pub cpu_count: u16,
    pub dimm_mib: Vec<u32>,
    pub slots: Vec<StoredSlotAttachment>,
}

impl Default for HardwareSection {
    fn default() -> Self {
        Self {
            machine_id: String::new(),
            cpu_model: String::new(),
            cpu_clock_mhz: None,
            cpu_engine: CpuEngine::default().as_str().to_owned(),
            rtc_clock: RtcClockMode::default().as_str().to_owned(),
            cpu_count: 1,
            dimm_mib: vec![128],
            slots: Vec::new(),
        }
    }
}

impl HardwareSection {
    pub fn total_ram_mib(&self) -> u32 {
        self.dimm_mib
            .iter()
            .copied()
            .fold(0u32, u32::saturating_add)
    }
}

/// `[firmware]` section of `machine.toml`.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct FirmwareSection {
    pub rom_path: String,
}

/// Per-port serial host binding under `[devices.serial_a]`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct SerialPortConfig {
    pub backend: SerialBackendKind,
    pub tcp_port: u16,
    pub log_path: String,
}

impl Default for SerialPortConfig {
    fn default() -> Self {
        Self {
            backend: SerialBackendKind::Console,
            tcp_port: 4520,
            log_path: String::new(),
        }
    }
}

/// Built-in Ethernet NIC configuration under `[devices.ethernet]`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct EthernetConfig {
    pub switch_id: Option<String>,
    pub connected: bool,
    pub mac_address: String,
}

impl Default for EthernetConfig {
    fn default() -> Self {
        Self {
            switch_id: Some(DEFAULT_NAT_SWITCH_ID.to_owned()),
            connected: true,
            mac_address: String::new(),
        }
    }
}

/// `[devices]` section of `machine.toml`.
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct DevicesSection {
    pub serial_a: SerialPortConfig,
    pub ethernet: EthernetConfig,
}

const TRACE_SUBSYSTEM_NAMES: [(TraceSubsystem, &str); 16] = [
    (TraceSubsystem::CPU, "cpu"),
    (TraceSubsystem::MMU, "mmu"),
    (TraceSubsystem::EXC, "exc"),
    (TraceSubsystem::BRIDGE, "bridge"),
    (TraceSubsystem::PCI, "pci"),
    (TraceSubsystem::MACIO, "macio"),
    (TraceSubsystem::DBDMA, "dbdma"),
    (TraceSubsystem::PMU, "pmu"),
    (TraceSubsystem::SERIAL, "serial"),
    (TraceSubsystem::STORAGE, "storage"),
    (TraceSubsystem::VIDEO, "video"),
    (TraceSubsystem::AUDIO, "audio"),
    (TraceSubsystem::NET, "net"),
    (TraceSubsystem::IRQ, "irq"),
    (TraceSubsystem::MACHINE, "machine"),
    (TraceSubsystem::VMM, "vmm"),
];

/// Trace verbosity level persisted under `[debug]` in `machine.toml`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StoredTraceLevel {
    Error,
    Warn,
    #[default]
    Info,
    Debug,
    Trace,
}

impl StoredTraceLevel {
    pub const fn to_trace_level(self) -> TraceLevel {
        match self {
            Self::Error => TraceLevel::Error,
            Self::Warn => TraceLevel::Warn,
            Self::Info => TraceLevel::Info,
            Self::Debug => TraceLevel::Debug,
            Self::Trace => TraceLevel::Trace,
        }
    }

    pub const fn from_trace_level(level: TraceLevel) -> Self {
        match level {
            TraceLevel::Error => Self::Error,
            TraceLevel::Warn => Self::Warn,
            TraceLevel::Info => Self::Info,
            TraceLevel::Debug => Self::Debug,
            TraceLevel::Trace => Self::Trace,
        }
    }
}

/// `[debug]` section of `machine.toml`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct DebugSection {
    pub fast_idle: bool,
    pub gdb_port: u16,
    pub trace_level: StoredTraceLevel,
    pub trace_subsystems: Vec<String>,
}

impl Default for DebugSection {
    fn default() -> Self {
        Self {
            fast_idle: false,
            gdb_port: 1234,
            trace_level: StoredTraceLevel::Info,
            trace_subsystems: TRACE_SUBSYSTEM_NAMES
                .iter()
                .map(|(_, name)| (*name).to_owned())
                .collect(),
        }
    }
}

impl DebugSection {
    /// Decodes the persisted trace verbosity and subsystem mask into a live [`TraceFilter`].
    pub fn trace_filter(&self) -> TraceFilter {
        let mut mask = TraceSubsystem::NONE;
        for raw in &self.trace_subsystems {
            let name = raw.trim().to_ascii_lowercase();
            if name == "all" {
                mask = TraceSubsystem::ALL;
                break;
            }
            if let Some((bit, _)) = TRACE_SUBSYSTEM_NAMES.iter().find(|(_, n)| *n == name) {
                mask |= *bit;
            }
        }
        TraceFilter::new(mask, self.trace_level.to_trace_level())
    }

    /// Updates persisted trace fields from a live [`TraceFilter`].
    pub fn set_trace_filter(&mut self, filter: TraceFilter) {
        self.trace_level = StoredTraceLevel::from_trace_level(filter.max_level);
        self.trace_subsystems = TRACE_SUBSYSTEM_NAMES
            .iter()
            .filter(|(bit, _)| filter.subsystems.contains(*bit))
            .map(|(_, name)| (*name).to_owned())
            .collect();
    }
}

/// Complete grouped per-VM profile persisted at `<library_root>/vms/<slug>/machine.toml`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct VmProfile {
    pub schema_version: u32,
    /// Directory slug populated from the folder name on disk (never serialized into TOML).
    #[serde(skip)]
    pub slug: String,
    pub vm: VmIdentitySection,
    pub hardware: HardwareSection,
    pub firmware: FirmwareSection,
    pub devices: DevicesSection,
    pub debug: DebugSection,
}

impl Default for VmProfile {
    fn default() -> Self {
        Self {
            schema_version: PROFILE_SCHEMA_VERSION,
            slug: String::new(),
            vm: VmIdentitySection::default(),
            hardware: HardwareSection::default(),
            firmware: FirmwareSection::default(),
            devices: DevicesSection::default(),
            debug: DebugSection::default(),
        }
    }
}

impl VmProfile {
    /// Builds a [`MachineSpec`] suitable for `rustyppc-machine` static validation and VM assembly.
    pub fn to_machine_spec(&self, rom_size_bytes: Option<usize>) -> MachineSpec {
        self.to_machine_spec_in_dir(rom_size_bytes, None)
    }

    /// Builds a [`MachineSpec`] resolving relative storage paths against `vm_dir` when provided.
    ///
    /// Empty-image `storage.ata-disk` entries are omitted so newly created VMs can boot firmware
    /// before a disk image is attached; `storage.atapi-cdrom` drives are always included so
    /// runtime hot-swap works on an initially empty tray.
    pub fn to_machine_spec_in_dir(
        &self,
        rom_size_bytes: Option<usize>,
        vm_dir: Option<&Path>,
    ) -> MachineSpec {
        let mut slots = Vec::with_capacity(self.hardware.slots.len());
        for stored in &self.hardware.slots {
            let mut att = stored.to_slot_attachment();
            let raw_img = match att.params.get("image") {
                Some(ParamValue::String(s)) => s.trim().to_owned(),
                _ => String::new(),
            };
            if (att.device_id == ATA_DISK_ID.0 || att.device_id == SCSI_DISK_ID.0)
                && raw_img.is_empty()
            {
                continue;
            }
            if !raw_img.is_empty() {
                let resolved = match vm_dir {
                    Some(dir) => resolve_profile_path(&raw_img, dir)
                        .map(|p| p.display().to_string())
                        .unwrap_or(raw_img),
                    None => raw_img,
                };
                att.params
                    .insert("image".to_owned(), ParamValue::String(resolved));
            } else {
                att.params.remove("image");
            }
            slots.push(att);
        }
        MachineSpec {
            schema_version: CURRENT_SCHEMA_VERSION,
            machine_id: self.hardware.machine_id.clone(),
            cpu_model: self.hardware.cpu_model.clone(),
            cpu_clock_mhz: self.hardware.cpu_clock_mhz,
            cpu_engine: CpuEngine::parse(&self.hardware.cpu_engine).unwrap_or_default(),
            cpu_count: self.hardware.cpu_count,
            dimm_mib: self.hardware.dimm_mib.clone(),
            rom_size_bytes,
            slots,
        }
    }

    /// Resolves `firmware.rom_path` relative to `vm_dir` when it is a relative path.
    pub fn resolved_rom_path(&self, vm_dir: &Path) -> Option<PathBuf> {
        resolve_profile_path(&self.firmware.rom_path, vm_dir)
    }

    /// Looks up the stored slot attachment for `slot_id`.
    pub fn slot_attachment(&self, slot_id: &str) -> Option<&StoredSlotAttachment> {
        self.hardware.slots.iter().find(|s| s.slot_id == slot_id)
    }

    /// Returns the raw configured `image` path string for `slot_id` (empty if unset).
    pub fn storage_image_raw(&self, slot_id: &str) -> &str {
        self.slot_attachment(slot_id)
            .and_then(|s| match s.params.get("image") {
                Some(StoredParamValue::Text(p)) => Some(p.as_str()),
                _ => None,
            })
            .unwrap_or("")
    }

    /// Resolves the configured `image` path for `slot_id` against `vm_dir`.
    pub fn resolved_slot_image(&self, slot_id: &str, vm_dir: &Path) -> Option<PathBuf> {
        resolve_profile_path(self.storage_image_raw(slot_id), vm_dir)
    }

    /// Returns the configured `read_only` flag for `slot_id` (falling back to `default`).
    pub fn storage_read_only(&self, slot_id: &str, default: bool) -> bool {
        self.slot_attachment(slot_id)
            .and_then(|s| match s.params.get("read_only") {
                Some(StoredParamValue::Bool(b)) => Some(*b),
                _ => None,
            })
            .unwrap_or(default)
    }

    /// Sets, updates, or clears (`device_id = None`) a storage slot attachment.
    pub fn set_storage_slot(
        &mut self,
        slot_id: &str,
        device_id: Option<&str>,
        image: String,
        read_only: bool,
    ) {
        self.hardware.slots.retain(|s| s.slot_id != slot_id);
        if let Some(dev) = device_id {
            let mut params = BTreeMap::new();
            params.insert("image".to_owned(), StoredParamValue::Text(image));
            params.insert("read_only".to_owned(), StoredParamValue::Bool(read_only));
            self.hardware.slots.push(StoredSlotAttachment {
                slot_id: slot_id.to_owned(),
                device_id: dev.to_owned(),
                params,
            });
        }
    }

    /// Updates only the `image` parameter of an existing storage slot attachment.
    pub fn set_storage_image(&mut self, slot_id: &str, image: String) {
        if let Some(slot) = self
            .hardware
            .slots
            .iter_mut()
            .find(|s| s.slot_id == slot_id)
        {
            slot.params
                .insert("image".to_owned(), StoredParamValue::Text(image));
        }
    }

    /// Returns the first configured optical CD-ROM slot ID (`ATAPI` or `SCSI`) on this VM, if any.
    pub fn first_cdrom_slot(&self) -> Option<&str> {
        self.hardware
            .slots
            .iter()
            .find(|s| s.device_id == ATAPI_CDROM_ID.0 || s.device_id == SCSI_CDROM_ID.0)
            .map(|s| s.slot_id.as_str())
    }

    /// Returns the first configured floppy drive slot ID on this VM, if any.
    pub fn first_floppy_slot(&self) -> Option<&str> {
        self.hardware
            .slots
            .iter()
            .find(|s| s.device_id == FLOPPY_DRIVE_ID.0)
            .map(|s| s.slot_id.as_str())
    }

    /// Returns the stored text parameter `key` on `slot_id`, if present.
    pub fn slot_text_param(&self, slot_id: &str, key: &str) -> Option<&str> {
        self.slot_attachment(slot_id)
            .and_then(|s| match s.params.get(key) {
                Some(StoredParamValue::Text(v)) => Some(v.as_str()),
                _ => None,
            })
    }

    /// Upserts a single text parameter `key` on `slot_id`, creating the slot entry if absent.
    pub fn set_slot_text_param(
        &mut self,
        slot_id: &str,
        device_id: &str,
        key: &str,
        value: String,
    ) {
        if let Some(slot) = self
            .hardware
            .slots
            .iter_mut()
            .find(|s| s.slot_id == slot_id)
        {
            slot.device_id = device_id.to_owned();
            slot.params
                .insert(key.to_owned(), StoredParamValue::Text(value));
        } else {
            let mut params = BTreeMap::new();
            params.insert(key.to_owned(), StoredParamValue::Text(value));
            self.hardware.slots.push(StoredSlotAttachment {
                slot_id: slot_id.to_owned(),
                device_id: device_id.to_owned(),
                params,
            });
        }
    }

    /// Replaces or clears an expansion/personality slot attachment, seeding any parameter defaults.
    pub fn set_expansion_slot(&mut self, slot_id: &str, device: Option<&DeviceDescriptor>) {
        self.hardware.slots.retain(|s| s.slot_id != slot_id);
        let Some(dev) = device else {
            return;
        };
        let mut params = BTreeMap::new();
        for p in dev.params {
            if let Some(def) = p.default {
                let val = match def {
                    ParamDefault::Bool(b) => StoredParamValue::Bool(b),
                    ParamDefault::Int(i) => StoredParamValue::Int(i),
                    ParamDefault::Str(s) => StoredParamValue::Text(s.to_owned()),
                };
                params.insert(p.key.to_owned(), val);
            }
        }
        self.hardware.slots.push(StoredSlotAttachment {
            slot_id: slot_id.to_owned(),
            device_id: dev.id.0.to_owned(),
            params,
        });
    }

    /// Updates a single parameter on an existing slot attachment.
    pub fn set_slot_param(&mut self, slot_id: &str, key: &str, value: StoredParamValue) {
        if let Some(slot) = self
            .hardware
            .slots
            .iter_mut()
            .find(|s| s.slot_id == slot_id)
        {
            slot.params.insert(key.to_owned(), value);
        }
    }
}

/// Builds the default slot layout for `desc` (`personality-0`, `floppy-0`, `ide0-master`, `ide1-master`).
pub fn default_storage_slots(desc: &MachineDescriptor) -> Vec<StoredSlotAttachment> {
    let mut out = Vec::new();
    if let Some(slot) = desc.slots.iter().find(|s| s.bus == BusKind::PERSONALITY) {
        out.push(StoredSlotAttachment {
            slot_id: slot.id.to_owned(),
            device_id: WHISPER_AUDIO_CARD_ID.0.to_owned(),
            params: BTreeMap::new(),
        });
    }
    if let Some(slot) = desc.slots.iter().find(|s| s.bus == BusKind::FLOPPY) {
        let mut params = BTreeMap::new();
        params.insert("image".to_owned(), StoredParamValue::Text(String::new()));
        params.insert("read_only".to_owned(), StoredParamValue::Bool(false));
        out.push(StoredSlotAttachment {
            slot_id: slot.id.to_owned(),
            device_id: FLOPPY_DRIVE_ID.0.to_owned(),
            params,
        });
    }
    if let Some(slot) = desc.find_slot("ide0-master")
        && slot.bus == BusKind::IDE
    {
        let mut params = BTreeMap::new();
        params.insert("image".to_owned(), StoredParamValue::Text(String::new()));
        params.insert("read_only".to_owned(), StoredParamValue::Bool(false));
        out.push(StoredSlotAttachment {
            slot_id: slot.id.to_owned(),
            device_id: ATA_DISK_ID.0.to_owned(),
            params,
        });
    }
    if let Some(slot) = desc.find_slot("ide1-master")
        && slot.bus == BusKind::IDE
    {
        let mut params = BTreeMap::new();
        params.insert("image".to_owned(), StoredParamValue::Text(String::new()));
        params.insert("read_only".to_owned(), StoredParamValue::Bool(true));
        out.push(StoredSlotAttachment {
            slot_id: slot.id.to_owned(),
            device_id: ATAPI_CDROM_ID.0.to_owned(),
            params,
        });
    }
    out
}

/// Resolves a profile-stored path relative to `vm_dir` when it is non-empty and relative.
pub fn resolve_profile_path(raw: &str, vm_dir: &Path) -> Option<PathBuf> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    let path = PathBuf::from(trimmed);
    if path.is_relative() {
        Some(vm_dir.join(path))
    } else {
        Some(path)
    }
}

/// Metadata for one persisted `RPS1` snapshot stored inside `vms/<slug>/snapshots/`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SnapshotEntry {
    pub id: String,
    pub parent_id: Option<String>,
    pub name: String,
    pub notes: String,
    pub created_at_unix: u64,
    pub size_bytes: u64,
    pub resolution: Option<(u32, u32)>,
}

/// Manifest stored at `vms/<slug>/snapshots/index.toml`.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct SnapshotIndex {
    pub schema_version: u32,
    pub snapshots: Vec<SnapshotEntry>,
}

impl Default for SnapshotIndex {
    fn default() -> Self {
        Self {
            schema_version: SNAPSHOT_INDEX_SCHEMA_VERSION,
            snapshots: Vec::new(),
        }
    }
}

/// Validation result for a firmware ROM path against a [`MachineDescriptor`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RomCheck {
    Valid { size_bytes: usize },
    OptionalEmpty,
    MissingRequired,
    Error(String),
}

/// Checks whether `rom_path` exists and satisfies `desc.rom` constraints.
pub fn validate_rom_path(rom_path: Option<&Path>, desc: &MachineDescriptor) -> RomCheck {
    let Some(path) = rom_path else {
        return if desc.rom.required {
            RomCheck::MissingRequired
        } else {
            RomCheck::OptionalEmpty
        };
    };
    let meta = match fs::metadata(path) {
        Ok(m) => m,
        Err(err) => return RomCheck::Error(format!("Cannot access ROM file: {err}")),
    };
    if !meta.is_file() {
        return RomCheck::Error("Selected ROM path is not a regular file.".to_owned());
    }
    let size = meta.len() as usize;
    if !desc.rom.allowed_sizes.is_empty() && !desc.rom.allowed_sizes.contains(&size) {
        let expected: Vec<String> = desc
            .rom
            .allowed_sizes
            .iter()
            .map(|&s| format_bytes(s as u64))
            .collect();
        return RomCheck::Error(format!(
            "ROM size {} does not match expected size ({}).",
            format_bytes(size as u64),
            expected.join(" / ")
        ));
    }
    RomCheck::Valid { size_bytes: size }
}

/// On-disk VM library managing `library.toml`, per-VM bundles, NVRAM/PRAM, previews, and snapshots.
pub struct VmLibrary {
    root: PathBuf,
    prefs: LibraryPrefs,
    vms: Vec<VmProfile>,
}

impl VmLibrary {
    /// Resolves the platform-standard application data directory for `RustyPPC`.
    pub fn default_root() -> PathBuf {
        if let Some(custom) = std::env::var_os("RUSTYPPC_LIBRARY_DIR")
            && !custom.is_empty()
        {
            return PathBuf::from(custom);
        }
        if let Some(dirs) = directories::BaseDirs::new() {
            dirs.data_local_dir().join("rustyppc")
        } else {
            PathBuf::from(".rustyppc")
        }
    }

    /// Opens (or initializes) a VM library rooted at `root`.
    pub fn open(root: PathBuf) -> Result<Self, String> {
        fs::create_dir_all(root.join("vms"))
            .map_err(|e| format!("failed to initialize VM library '{}': {e}", root.display()))?;

        let prefs_path = root.join("library.toml");
        let mut prefs = match fs::read_to_string(&prefs_path) {
            Ok(raw) => toml::from_str::<LibraryPrefs>(raw.trim_start_matches('\u{feff}'))
                .unwrap_or_default(),
            Err(err) if err.kind() == io::ErrorKind::NotFound => LibraryPrefs::default(),
            Err(err) => return Err(format!("failed to read '{}': {err}", prefs_path.display())),
        };
        prefs.dock.normalize();
        if prefs.switches.is_empty() {
            prefs.switches = default_virtual_switches();
        }

        let mut lib = Self {
            root,
            prefs,
            vms: Vec::new(),
        };
        lib.reload_vms()?;
        Ok(lib)
    }

    pub fn root(&self) -> &Path {
        &self.root
    }

    pub fn prefs(&self) -> &LibraryPrefs {
        &self.prefs
    }

    pub fn prefs_mut(&mut self) -> &mut LibraryPrefs {
        &mut self.prefs
    }

    pub fn save_prefs(&self) -> Result<(), String> {
        let raw = toml::to_string_pretty(&self.prefs)
            .map_err(|e| format!("failed to serialize library.toml: {e}"))?;
        write_atomic(&self.root.join("library.toml"), raw.as_bytes())
    }

    pub fn vms(&self) -> &[VmProfile] {
        &self.vms
    }

    pub fn get(&self, slug: &str) -> Option<&VmProfile> {
        self.vms.iter().find(|vm| vm.slug == slug)
    }

    pub fn vm_dir(&self, slug: &str) -> PathBuf {
        self.root.join("vms").join(slug)
    }

    pub fn nvram_path(&self, slug: &str) -> PathBuf {
        self.vm_dir(slug).join("nvram.bin")
    }

    pub fn pram_path(&self, slug: &str) -> PathBuf {
        self.vm_dir(slug).join("pram.bin")
    }

    pub fn preview_path(&self, slug: &str) -> PathBuf {
        self.vm_dir(slug).join("preview.png")
    }

    pub fn snapshots_dir(&self, slug: &str) -> PathBuf {
        self.vm_dir(slug).join("snapshots")
    }

    pub fn snapshot_blob_path(&self, slug: &str, snap_id: &str) -> PathBuf {
        self.snapshots_dir(slug).join(format!("{snap_id}.rps"))
    }

    pub fn snapshot_preview_path(&self, slug: &str, snap_id: &str) -> PathBuf {
        self.snapshots_dir(slug).join(format!("{snap_id}.png"))
    }

    /// Re-scans `vms/*/machine.toml` from disk in deterministic creation order.
    pub fn reload_vms(&mut self) -> Result<(), String> {
        let mut loaded = Vec::new();
        let vms_root = self.root.join("vms");
        let entries = fs::read_dir(&vms_root)
            .map_err(|e| format!("failed to read '{}': {e}", vms_root.display()))?;
        for entry in entries.flatten() {
            let path = entry.path();
            if !path.is_dir() {
                continue;
            }
            let toml_path = path.join("machine.toml");
            let Ok(raw) = fs::read_to_string(&toml_path) else {
                continue;
            };
            if let Ok(mut profile) = toml::from_str::<VmProfile>(raw.trim_start_matches('\u{feff}'))
                && let Some(dir_name) = path.file_name().and_then(|s| s.to_str())
            {
                profile.slug = dir_name.to_owned();
                if profile.devices.ethernet.mac_address.trim().is_empty() {
                    profile.devices.ethernet.mac_address =
                        deterministic_mac_for_slug(&profile.slug);
                }
                loaded.push(profile);
            }
        }
        loaded.sort_by(|a, b| {
            a.vm.created_at_unix
                .cmp(&b.vm.created_at_unix)
                .then_with(|| a.vm.name.to_lowercase().cmp(&b.vm.name.to_lowercase()))
        });
        self.vms = loaded;
        Ok(())
    }

    /// Creates a new VM directory with a unique slug referencing the configured external ROM path.
    pub fn create_vm(&mut self, mut profile: VmProfile) -> Result<String, String> {
        let base_slug = slugify(&profile.vm.name);
        let slug = self.allocate_unique_slug(&base_slug);
        profile.schema_version = PROFILE_SCHEMA_VERSION;
        profile.slug = slug.clone();
        if profile.vm.created_at_unix == 0 {
            profile.vm.created_at_unix = now_unix_secs();
        }
        if profile.devices.ethernet.mac_address.trim().is_empty() {
            let used: Vec<String> = self
                .vms
                .iter()
                .map(|v| v.devices.ethernet.mac_address.clone())
                .collect();
            profile.devices.ethernet.mac_address = generate_unique_mac(&used);
        }

        let dir = self.vm_dir(&slug);
        fs::create_dir_all(dir.join("snapshots"))
            .map_err(|e| format!("failed to create VM directory '{}': {e}", dir.display()))?;

        write_profile_file(&dir.join("machine.toml"), &profile)?;
        self.vms.push(profile);
        Ok(slug)
    }

    /// Persists an updated [`VmProfile`] atomically to `machine.toml`.
    pub fn save_profile(&mut self, profile: &VmProfile) -> Result<(), String> {
        let dir = self.vm_dir(&profile.slug);
        fs::create_dir_all(&dir)
            .map_err(|e| format!("failed to create VM directory '{}': {e}", dir.display()))?;
        write_profile_file(&dir.join("machine.toml"), profile)?;
        if let Some(slot) = self.vms.iter_mut().find(|v| v.slug == profile.slug) {
            *slot = profile.clone();
        }
        Ok(())
    }

    /// Clones a VM profile and its managed NVRAM/PRAM/local ROM files into a new unique VM bundle.
    pub fn clone_vm(&mut self, source_slug: &str, new_name: String) -> Result<String, String> {
        let src = self
            .get(source_slug)
            .ok_or_else(|| format!("VM '{source_slug}' not found"))?
            .clone();
        let src_dir = self.vm_dir(source_slug);
        let rom_was_local = !src.firmware.rom_path.trim().is_empty()
            && Path::new(src.firmware.rom_path.trim()).is_relative();

        let mut cloned = src;
        cloned.vm.name = new_name;
        cloned.vm.created_at_unix = now_unix_secs();
        // Always allocate a fresh station MAC on clone so both VMs can share a virtual switch.
        cloned.devices.ethernet.mac_address.clear();
        let new_slug = self.create_vm(cloned)?;
        let dst_dir = self.vm_dir(&new_slug);

        for file in ["nvram.bin", "pram.bin", "preview.png"] {
            let from = src_dir.join(file);
            if from.is_file() {
                let _ = fs::copy(from, dst_dir.join(file));
            }
        }
        if rom_was_local
            && let Some(profile) = self.get(&new_slug)
            && let Some(src_rom) = profile.resolved_rom_path(&src_dir)
            && src_rom.is_file()
            && let Some(dst_rom) = profile.resolved_rom_path(&dst_dir)
        {
            let _ = fs::copy(src_rom, dst_rom);
        }
        Ok(new_slug)
    }

    /// Permanently removes a VM's managed directory (`vms/<slug>/`); never touches external ROM files.
    pub fn delete_vm(&mut self, slug: &str) -> Result<(), String> {
        let dir = self.vm_dir(slug);
        if dir.exists() {
            fs::remove_dir_all(&dir)
                .map_err(|e| format!("failed to delete '{}': {e}", dir.display()))?;
        }
        self.vms.retain(|v| v.slug != slug);
        if self.prefs.last_selected_vm.as_deref() == Some(slug) {
            self.prefs.last_selected_vm = self.vms.first().map(|v| v.slug.clone());
            let _ = self.save_prefs();
        }
        Ok(())
    }

    /// Lists persisted snapshots for `slug` ordered newest-first.
    pub fn list_snapshots(&self, slug: &str) -> Vec<SnapshotEntry> {
        let mut entries = self.load_snapshot_index(slug).snapshots;
        entries.sort_by_key(|a| std::cmp::Reverse(a.created_at_unix));
        entries
    }

    /// Saves a new `RPS1` snapshot blob, optional RGBA preview PNG, and updates `index.toml`.
    pub fn save_snapshot(
        &self,
        slug: &str,
        name: String,
        notes: String,
        parent_id: Option<String>,
        rps_bytes: &[u8],
        preview: Option<(u32, u32, &[u8])>,
    ) -> Result<SnapshotEntry, String> {
        let snap_dir = self.snapshots_dir(slug);
        fs::create_dir_all(&snap_dir)
            .map_err(|e| format!("failed to create '{}': {e}", snap_dir.display()))?;

        let created = now_unix_secs();
        let mut index = self.load_snapshot_index(slug);
        let mut seq = 1u32;
        let id = loop {
            let candidate = format!("snap-{created}-{seq:02}");
            if !index.snapshots.iter().any(|s| s.id == candidate)
                && !self.snapshot_blob_path(slug, &candidate).exists()
            {
                break candidate;
            }
            seq = seq.saturating_add(1);
        };

        write_atomic(&self.snapshot_blob_path(slug, &id), rps_bytes)?;

        let resolution = if let Some((w, h, rgba)) = preview
            && w > 0
            && h > 0
        {
            let _ = encode_rgba_png(&self.snapshot_preview_path(slug, &id), w, h, rgba);
            let _ = encode_rgba_png(&self.preview_path(slug), w, h, rgba);
            Some((w, h))
        } else {
            None
        };

        let entry = SnapshotEntry {
            id,
            parent_id,
            name,
            notes,
            created_at_unix: created,
            size_bytes: rps_bytes.len() as u64,
            resolution,
        };
        index.snapshots.push(entry.clone());
        self.write_snapshot_index(slug, &index)?;
        Ok(entry)
    }

    pub fn load_snapshot_bytes(&self, slug: &str, snap_id: &str) -> Result<Vec<u8>, String> {
        let path = self.snapshot_blob_path(slug, snap_id);
        fs::read(&path).map_err(|e| format!("failed to read snapshot '{}': {e}", path.display()))
    }

    pub fn delete_snapshot(&self, slug: &str, snap_id: &str) -> Result<(), String> {
        let mut index = self.load_snapshot_index(slug);
        index.snapshots.retain(|s| s.id != snap_id);
        self.write_snapshot_index(slug, &index)?;
        let _ = fs::remove_file(self.snapshot_blob_path(slug, snap_id));
        let _ = fs::remove_file(self.snapshot_preview_path(slug, snap_id));
        Ok(())
    }

    pub fn save_preview_png(
        &self,
        slug: &str,
        width: u32,
        height: u32,
        rgba: &[u8],
    ) -> Result<(), String> {
        if width == 0 || height == 0 {
            return Ok(());
        }
        encode_rgba_png(&self.preview_path(slug), width, height, rgba)
    }

    fn load_snapshot_index(&self, slug: &str) -> SnapshotIndex {
        let path = self.snapshots_dir(slug).join("index.toml");
        fs::read_to_string(&path)
            .ok()
            .and_then(|raw| {
                toml::from_str::<SnapshotIndex>(raw.trim_start_matches('\u{feff}')).ok()
            })
            .unwrap_or_default()
    }

    fn write_snapshot_index(&self, slug: &str, index: &SnapshotIndex) -> Result<(), String> {
        let path = self.snapshots_dir(slug).join("index.toml");
        let raw = toml::to_string_pretty(index)
            .map_err(|e| format!("failed to serialize snapshot index: {e}"))?;
        write_atomic(&path, raw.as_bytes())
    }

    fn allocate_unique_slug(&self, base: &str) -> String {
        let clean = if base.is_empty() { "powermac" } else { base };
        if !self.slug_exists(clean) {
            return clean.to_owned();
        }
        for idx in 2u32..10_000 {
            let candidate = format!("{clean}-{idx}");
            if !self.slug_exists(&candidate) {
                return candidate;
            }
        }
        format!("{clean}-{}", now_unix_secs())
    }

    fn slug_exists(&self, slug: &str) -> bool {
        self.vms.iter().any(|v| v.slug == slug) || self.vm_dir(slug).exists()
    }
}

/// Writes `bytes` to a sibling `.tmp` file and atomically renames it over `path`.
pub fn write_atomic(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create '{}': {e}", parent.display()))?;
    }
    let tmp_name = format!(
        ".{}.{}.tmp",
        path.file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("rustyppc"),
        std::process::id()
    );
    let tmp_path = path.with_file_name(tmp_name);
    fs::write(&tmp_path, bytes).map_err(|e| {
        format!(
            "failed to write temporary file '{}': {e}",
            tmp_path.display()
        )
    })?;
    fs::rename(&tmp_path, path).map_err(|e| {
        let _ = fs::remove_file(&tmp_path);
        format!("failed to replace '{}': {e}", path.display())
    })
}

fn write_profile_file(path: &Path, profile: &VmProfile) -> Result<(), String> {
    let raw = toml::to_string_pretty(profile)
        .map_err(|e| format!("failed to serialize machine.toml: {e}"))?;
    write_atomic(path, raw.as_bytes())
}

/// Converts an arbitrary display name into a filesystem-safe lowercase slug.
pub fn slugify(name: &str) -> String {
    let mut out = String::new();
    let mut prev_dash = false;
    for ch in name.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_dash = false;
        } else if !prev_dash && !out.is_empty() {
            out.push('-');
            prev_dash = true;
        }
    }
    while out.ends_with('-') {
        out.pop();
    }
    if out.len() > 48 {
        out.truncate(48);
        while out.ends_with('-') {
            out.pop();
        }
    }
    if out.is_empty() {
        "powermac".to_owned()
    } else {
        out
    }
}

/// Encodes an `RGBA8888` pixel buffer into a standard PNG file.
pub fn encode_rgba_png(path: &Path, width: u32, height: u32, rgba: &[u8]) -> Result<(), String> {
    let expected = (width as usize)
        .saturating_mul(height as usize)
        .saturating_mul(4);
    if rgba.len() < expected {
        return Err(format!(
            "RGBA buffer too small: got {} bytes, expected {expected}",
            rgba.len()
        ));
    }
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create '{}': {e}", parent.display()))?;
    }
    let file =
        File::create(path).map_err(|e| format!("failed to create '{}': {e}", path.display()))?;
    let mut encoder = png::Encoder::new(BufWriter::new(file), width, height);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder
        .write_header()
        .map_err(|e| format!("PNG header error: {e}"))?;
    writer
        .write_image_data(&rgba[..expected])
        .map_err(|e| format!("PNG encode error: {e}"))
}

/// Decodes a PNG file into `(width, height, rgba_bytes)`.
pub fn decode_rgba_png(path: &Path) -> Result<(u32, u32, Vec<u8>), String> {
    let file = File::open(path).map_err(|e| format!("failed to open '{}': {e}", path.display()))?;
    let mut decoder = png::Decoder::new(io::BufReader::new(file));
    decoder.set_transformations(png::Transformations::EXPAND | png::Transformations::ALPHA);
    let mut reader = decoder
        .read_info()
        .map_err(|e| format!("PNG decode error: {e}"))?;
    let buf_len = reader
        .output_buffer_size()
        .ok_or_else(|| "PNG frame buffer size overflow".to_owned())?;
    let mut buf = vec![0u8; buf_len];
    let info = reader
        .next_frame(&mut buf)
        .map_err(|e| format!("PNG frame decode error: {e}"))?;
    let bytes = &buf[..info.buffer_size()];
    let rgba = match info.color_type {
        png::ColorType::Rgba => bytes.to_vec(),
        png::ColorType::Rgb => {
            let mut out = Vec::with_capacity((info.width * info.height * 4) as usize);
            for &[r, g, b] in bytes.as_chunks::<3>().0 {
                out.extend_from_slice(&[r, g, b, 255]);
            }
            out
        }
        png::ColorType::GrayscaleAlpha => {
            let mut out = Vec::with_capacity((info.width * info.height * 4) as usize);
            for &[g, a] in bytes.as_chunks::<2>().0 {
                out.extend_from_slice(&[g, g, g, a]);
            }
            out
        }
        png::ColorType::Grayscale => {
            let mut out = Vec::with_capacity((info.width * info.height * 4) as usize);
            for &g in bytes {
                out.extend_from_slice(&[g, g, g, 255]);
            }
            out
        }
        other => return Err(format!("unsupported PNG color type: {other:?}")),
    };
    Ok((info.width, info.height, rgba))
}

/// Returns current UNIX epoch seconds.
pub fn now_unix_secs() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs())
}

/// Formats a byte count cleanly (`B`, `KiB`, `MiB`).
pub fn format_bytes(bytes: u64) -> String {
    const KIB: u64 = 1024;
    const MIB: u64 = 1024 * 1024;
    const GIB: u64 = 1024 * 1024 * 1024;
    if bytes < KIB {
        format!("{bytes} B")
    } else if bytes < MIB {
        format!("{:.1} KiB", (bytes as f64) / (KIB as f64))
    } else if bytes < GIB {
        format!("{:.2} MiB", (bytes as f64) / (MIB as f64))
    } else {
        format!("{:.2} GiB", (bytes as f64) / (GIB as f64))
    }
}

/// Formats a UNIX timestamp as `YYYY-MM-DD HH:MM:SS UTC`.
pub fn format_utc_timestamp(secs: u64) -> String {
    let days = (secs / 86_400) as i64;
    let rem = secs % 86_400;
    let hour = rem / 3600;
    let minute = (rem % 3600) / 60;
    let second = rem % 60;

    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = if month <= 2 { y + 1 } else { y };

    format!("{year:04}-{month:02}-{day:02} {hour:02}:{minute:02}:{second:02} UTC")
}

/// Packs `total_mib` across `topology.dimm_slots` using only sizes in `topology.allowed_dimm_mib`.
pub fn split_dimms_for_ram(total_mib: u32, topology: &MemoryTopology) -> Result<Vec<u32>, String> {
    if total_mib < topology.min_total_mib || total_mib > topology.max_total_mib {
        return Err(format!(
            "RAM {total_mib} MiB outside board range {}..={} MiB",
            topology.min_total_mib, topology.max_total_mib
        ));
    }

    let mut sizes: Vec<u32> = topology.allowed_dimm_mib.to_vec();
    sizes.sort_unstable_by(|a, b| b.cmp(a));
    sizes.dedup();

    let mut chosen = Vec::with_capacity(topology.dimm_slots);
    if pack_slots(total_mib, topology.dimm_slots, &sizes, 0, &mut chosen) {
        return Ok(chosen);
    }

    Err(format!(
        "cannot represent {total_mib} MiB across {} DIMM slot(s)",
        topology.dimm_slots
    ))
}

fn pack_slots(
    remaining: u32,
    slots_left: usize,
    sizes_desc: &[u32],
    start_idx: usize,
    chosen: &mut Vec<u32>,
) -> bool {
    if slots_left == 0 {
        return remaining == 0;
    }
    for (idx, &size) in sizes_desc.iter().enumerate().skip(start_idx) {
        if size > remaining {
            continue;
        }
        chosen.push(size);
        if pack_slots(remaining - size, slots_left - 1, sizes_desc, idx, chosen) {
            return true;
        }
        chosen.pop();
    }
    false
}

/// Parses an IPv4 dotted-quad string into big-endian octets.
pub fn parse_ipv4(raw: &str) -> Result<[u8; 4], String> {
    raw.trim()
        .parse::<Ipv4Addr>()
        .map(|ip| ip.octets())
        .map_err(|_| format!("'{}' is not a valid IPv4 address", raw.trim()))
}

/// Parses a unicast Ethernet MAC address (`XX:XX:XX:XX:XX:XX` or `XX-XX-XX-XX-XX-XX`).
pub fn parse_mac_address(raw: &str) -> Result<[u8; 6], String> {
    let trimmed = raw.trim();
    let sep = if trimmed.contains(':') {
        ':'
    } else if trimmed.contains('-') {
        '-'
    } else {
        return Err("MAC address must use XX:XX:XX:XX:XX:XX format.".to_owned());
    };
    let parts: Vec<&str> = trimmed.split(sep).collect();
    if parts.len() != 6 {
        return Err("MAC address must contain 6 hexadecimal octets.".to_owned());
    }
    let mut mac = [0u8; 6];
    for (slot, part) in mac.iter_mut().zip(parts) {
        if part.len() != 2 {
            return Err(format!("Invalid MAC octet '{part}'."));
        }
        *slot = u8::from_str_radix(part, 16)
            .map_err(|_| format!("Invalid hexadecimal MAC octet '{part}'."))?;
    }
    if mac == [0; 6] || mac == [0xFF; 6] || (mac[0] & 0x01) != 0 {
        return Err("MAC address must be a non-zero unicast address.".to_owned());
    }
    Ok(mac)
}

/// Formats a 6-byte Ethernet MAC address in canonical uppercase colon notation.
pub fn format_mac_address(mac: [u8; 6]) -> String {
    format!(
        "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
    )
}

/// Generates a unique Apple-OUI (`00:05:02:xx:xx:xx`) unicast MAC avoiding `existing`.
pub fn generate_unique_mac(existing: &[String]) -> String {
    let used: Vec<[u8; 6]> = existing
        .iter()
        .filter_map(|s| parse_mac_address(s).ok())
        .collect();
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0u64, |d| d.as_nanos() as u64);
    let pid = u64::from(std::process::id());
    for attempt in 0u64..1024 {
        let seq = MAC_ENTROPY_COUNTER.fetch_add(1, Ordering::Relaxed);
        let mut h = nanos.wrapping_mul(0x517C_C1B7_2722_0A95)
            ^ pid.wrapping_mul(0x9E37_79B9_7F4A_7C15)
            ^ seq
                .wrapping_add(attempt)
                .wrapping_mul(0xBF58_476D_1CE4_E5B9);
        h ^= h >> 30;
        h = h.wrapping_mul(0x94D0_49BB_1331_11EB);
        h ^= h >> 31;
        let mac = [
            0x00,
            0x05,
            0x02,
            ((h >> 16) & 0xFF) as u8,
            ((h >> 8) & 0xFF) as u8,
            (h & 0xFF) as u8,
        ];
        if (mac[3] != 0 || mac[4] != 0 || mac[5] != 0) && !used.contains(&mac) {
            return format_mac_address(mac);
        }
    }
    "00:05:02:01:02:03".to_owned()
}

/// Derives a deterministic Apple-OUI (`00:05:02:xx:xx:xx`) MAC from a VM directory slug.
pub fn deterministic_mac_for_slug(slug: &str) -> String {
    let mut hash: u32 = 0x811C_9DC5;
    for b in slug.as_bytes() {
        hash ^= u32::from(*b);
        hash = hash.wrapping_mul(0x0100_0193);
    }
    let b3 = ((hash >> 16) & 0xFF) as u8;
    let b4 = ((hash >> 8) & 0xFF) as u8;
    let b5 = ((hash & 0xFF) as u8).max(1);
    format_mac_address([0x00, 0x05, 0x02, b3, b4, b5])
}

fn gateway_mac_for_switch_id(id: &str) -> [u8; 6] {
    let mut hash: u32 = 0x811C_9DC5;
    for b in id.as_bytes() {
        hash ^= u32::from(*b);
        hash = hash.wrapping_mul(0x0100_0193);
    }
    [
        0x02,
        0x52,
        0x50,
        ((hash >> 16) & 0xFF) as u8,
        ((hash >> 8) & 0xFF) as u8,
        ((hash & 0xFF) as u8).max(2),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unique_temp_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "rustyppc-core-store-{tag}-{}-{}",
            std::process::id(),
            now_unix_secs()
        ));
        let _ = fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn grouped_machine_toml_persists_clones_snapshots_and_deletes_without_touching_external_rom() {
        let root = unique_temp_dir("roundtrip");
        let ext_rom = root.join("external_rom.bin");
        fs::create_dir_all(&root).unwrap();
        fs::write(&ext_rom, [0xAAu8; 16]).unwrap();

        let mut lib = VmLibrary::open(root.join("lib")).expect("open fresh library");
        assert!(lib.vms().is_empty());

        let mut profile = VmProfile::default();
        profile.vm.name = "Beige G3 Workbench".to_owned();
        profile.hardware.machine_id = "apple.gossamer-rev-bc".to_owned();
        profile.hardware.cpu_model = "mpc750".to_owned();
        profile.hardware.dimm_mib = vec![128, 0, 0];
        profile.firmware.rom_path = ext_rom.display().to_string();
        profile.debug.fast_idle = true;

        let slug = lib.create_vm(profile).expect("create VM");
        assert_eq!(slug, "beige-g3-workbench");

        let toml_text = fs::read_to_string(lib.vm_dir(&slug).join("machine.toml")).unwrap();
        assert!(toml_text.contains("[vm]"));
        assert!(toml_text.contains("[hardware]"));
        assert!(toml_text.contains("[firmware]"));
        assert!(!toml_text.contains("[display]"));
        assert!(toml_text.contains("[devices.serial_a]"));
        assert!(toml_text.contains("[devices.ethernet]"));
        assert!(toml_text.contains("[debug]"));
        assert!(!toml_text.contains("[boot]"));

        // Default library pre-populates Default NAT + Internal LAN switches.
        assert_eq!(lib.prefs().switches.len(), 2);
        assert_eq!(lib.prefs().switches[0].id, DEFAULT_NAT_SWITCH_ID);
        assert_eq!(lib.prefs().switches[1].id, INTERNAL_LAN_SWITCH_ID);

        // Fresh VM auto-assigns a valid Apple OUI station MAC.
        let orig_mac = lib.get(&slug).unwrap().devices.ethernet.mac_address.clone();
        assert!(orig_mac.starts_with("00:05:02:"));
        assert!(parse_mac_address(&orig_mac).is_ok());

        // Global display preferences persist in library.toml across reopen.
        lib.prefs_mut().scale_mode = ScaleMode::Double;
        lib.prefs_mut().filter_mode = FilterMode::Nearest;
        lib.save_prefs().expect("save library prefs");
        let reopened = VmLibrary::open(lib.root().to_path_buf()).expect("reopen library");
        assert_eq!(reopened.prefs().scale_mode, ScaleMode::Double);
        assert_eq!(reopened.prefs().filter_mode, FilterMode::Nearest);

        // Save snapshot + PNG preview roundtrip.
        let rgba = vec![0x10, 0x20, 0x30, 0xFF, 0xFF, 0x80, 0x00, 0xFF];
        let snap = lib
            .save_snapshot(
                &slug,
                "Clean OF".to_owned(),
                "At 0 >".to_owned(),
                None,
                b"RPS1-blob",
                Some((2, 1, &rgba)),
            )
            .expect("save snapshot");
        let (w, h, px) = decode_rgba_png(&lib.snapshot_preview_path(&slug, &snap.id)).unwrap();
        assert_eq!((w, h, px), (2, 1, rgba));

        // Clone allocates a unique slug, regenerates MAC, and keeps external ROM intact.
        let cloned = lib
            .clone_vm(&slug, "Beige G3 Workbench".to_owned())
            .expect("clone VM");
        assert_eq!(cloned, "beige-g3-workbench-2");
        assert_eq!(
            lib.get(&cloned).unwrap().firmware.rom_path,
            ext_rom.display().to_string()
        );
        assert_ne!(
            lib.get(&cloned).unwrap().devices.ethernet.mac_address,
            orig_mac
        );

        // Deleting external-ROM VM removes its bundle but leaves external ROM intact.
        lib.delete_vm(&slug).unwrap();
        assert!(!lib.vm_dir(&slug).exists());
        assert!(ext_rom.is_file());

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn utc_timestamp_formatting_matches_reference_dates() {
        assert_eq!(format_utc_timestamp(0), "1970-01-01 00:00:00 UTC");
        assert_eq!(
            format_utc_timestamp(1_700_000_000),
            "2023-11-14 22:13:20 UTC"
        );
    }

    #[test]
    fn debug_trace_filter_persists_custom_empty_and_legacy_profiles() {
        let legacy: VmProfile = toml::from_str(
            r#"
            [debug]
            fast_idle = true
            gdb_port = 4444
            "#,
        )
        .expect("parse legacy profile without trace keys");
        assert_eq!(legacy.debug.trace_filter(), TraceFilter::default());

        let mut custom = VmProfile::default();
        let wanted = TraceFilter::new(
            TraceSubsystem::STORAGE | TraceSubsystem::DBDMA | TraceSubsystem::IRQ,
            TraceLevel::Debug,
        );
        custom.debug.set_trace_filter(wanted);
        let text = toml::to_string_pretty(&custom).expect("serialize custom filter");
        let reloaded: VmProfile = toml::from_str(&text).expect("reload custom filter");
        assert_eq!(reloaded.debug.trace_filter(), wanted);

        let empty = TraceFilter::new(TraceSubsystem::NONE, TraceLevel::Warn);
        custom.debug.set_trace_filter(empty);
        let empty_text = toml::to_string_pretty(&custom).expect("serialize empty filter");
        let reloaded_empty: VmProfile = toml::from_str(&empty_text).expect("reload empty filter");
        assert_eq!(reloaded_empty.debug.trace_filter(), empty);
    }

    #[test]
    fn virtual_switch_and_mac_validation_rejects_invalid_inputs() {
        assert!(parse_mac_address("00:05:02:11:22:33").is_ok());
        assert!(parse_mac_address("01:05:02:11:22:33").is_err()); // multicast
        assert!(parse_mac_address("00:00:00:00:00:00").is_err());
        assert!(parse_mac_address("not-a-mac").is_err());

        let mut sw = StoredVirtualSwitch::default();
        assert!(sw.to_switch_config().is_ok());
        sw.tftp_root = std::env::temp_dir().display().to_string();
        sw.boot_file = "ofwboot.xcf".to_owned();
        assert!(sw.to_switch_config().is_ok());
        sw.boot_file = "a".repeat(128);
        assert!(sw.to_switch_config().is_err());
        sw.boot_file = "ofwboot.xcf".to_owned();
        sw.tftp_root = std::env::temp_dir()
            .join("rustyppc-definitely-missing-tftp-dir")
            .display()
            .to_string();
        assert!(sw.to_switch_config().is_err());
        sw.tftp_root.clear();
        sw.nfs_root = std::env::temp_dir().display().to_string();
        sw.nfs_export = "/export".to_owned();
        assert!(sw.to_switch_config().is_ok());
        sw.nfs_export = "/../bad".to_owned();
        assert!(sw.to_switch_config().is_err());
        sw.nfs_export = "/export".to_owned();
        sw.nfs_root.clear();
        sw.dhcp_start = "10.0.2.1".to_owned(); // overlaps gateway
        assert!(sw.to_switch_config().is_err());
        sw.dhcp_start = "10.0.3.10".to_owned(); // outside /24
        assert!(sw.to_switch_config().is_err());
        sw.mode = StoredSwitchMode::Internal;
        assert!(sw.to_switch_config().is_ok());
    }
}
