//! Root MVC controller (`AppController`) implementing pure `Action -> Vec<Effect>` control flow.
//!
//! All VM library mutations, command enablement rules, VMware-style stopped-Summary vs active-Display
//! routing, modal workflows, and status-bar models live here; native OS shells only render the
//! read-only snapshots returned by `AppController` and execute emitted [`Effect`]s.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;

use rustyppc_debug::trace::TraceFilter;
use rustyppc_devices::input::{HostInputEvent, HostKey, MouseButton};
use rustyppc_devices::video::monitor::MonitorPreset;
use rustyppc_machine::catalog::device::{BusKind, ParamKind};
use rustyppc_machine::catalog::machine::MachineFamily;
use rustyppc_machine::catalog::storage::{
    ATA_DISK_ID, ATAPI_CDROM_ID, FLOPPY_DRIVE_ID, SCSI_CDROM_ID, SCSI_DISK_ID,
};
use rustyppc_vmm::display::DisplayViewport;
use rustyppc_vmm::state::VmState;
use rustyppc_vmm::storage::{create_raw_disk_image, create_raw_floppy_image};

use crate::core::dock::{DockDropTarget, DockLayoutState, DockPanelId, DockSide};
use crate::core::forms::{
    self, AppSettingsCategory, Enabled, FieldActionId, FieldId, FormSection, FormValidation,
    NewDiskDraft, SettingsCategory, StatusTone, WizardDraft, WizardStep,
};
use crate::core::keymap::{CaptureKeyAction, InputCapture, PhysicalKey};
use crate::core::runtime::{BootMode, LiveVm, VmRuntime, WakeSink};
use crate::core::store::{
    FilterMode, LibraryPrefs, RomCheck, ScaleMode, SerialBackendKind, SnapshotEntry,
    StoredParamValue, StoredSwitchMode, StoredVirtualSwitch, ThemeMode, VmLibrary, VmProfile,
    WindowGeometry, default_storage_slots, encode_rgba_png, format_bytes, format_mac_address,
    generate_unique_mac, now_unix_secs, parse_mac_address, resolve_profile_path,
    split_dimms_for_ram, validate_rom_path,
};

/// Unified command identifier shared by native menu bars, command bars, shortcuts, and LEDs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CommandId {
    // File (global / library)
    NewMachine,
    OpenLibraryFolder,
    OpenAppSettings,
    Quit,
    // Machine (selected VM)
    PowerOn,
    BootToOpenFirmware,
    Pause,
    Resume,
    SoftReset,
    HardReset,
    ResetToOpenFirmware,
    PowerOff,
    TapCmdOptOF,
    TapCmdOptPR,
    TapPowerKey,
    SaveSnapshot,
    OpenSnapshots,
    Screenshot,
    InsertCdImage,
    EjectCd,
    InsertFloppyImage,
    OpenVmSettings,
    DuplicateMachine,
    RevealMachineFolder,
    DeleteMachine,
    // View
    ScaleFit,
    ScaleActual,
    ScaleDouble,
    ScaleStretch,
    FilterLinear,
    FilterNearest,
    ToggleFullscreen,
    SizeWindowToDisplay,
    ThemeSystem,
    ThemeLight,
    ThemeDark,
    // Tools / Devices
    OpenSerialConsole,
    ToggleGdbServer,
    OpenDebugTrace,
    // Help
    About,
}

/// Enablement and checkmark state for a menu item or toolbar button.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CommandState {
    pub enabled: Enabled,
    pub checked: bool,
}

/// Secondary native window / modal managed by the shell.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SubWindow {
    NewMachineWizard,
    AppSettings,
    MachineSettings,
    NewDiskDialog,
    Snapshots,
    SerialConsole,
    DebugTrace,
}

/// Correlates an OS modal dialog / file picker with the controller continuation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DialogId {
    ConfirmDeleteVm(String),
    PickRomWizard,
    PickRomSettings,
    PickSerialLogSettings,
    SaveScreenshot(String),
    ImportNvram(String),
    ExportNvram(String),
    ImportPram(String),
    ExportPram(String),
    ExportTrace(String),
    PickStorageImage {
        slot: u8,
        kind: SummaryDriveKind,
    },
    PickExpansionParam {
        slot: u8,
        param: u8,
    },
    PickNewDiskPath,
    CreateFloppyImage {
        slot: u8,
    },
    HotInsertMedia {
        slug: String,
        slot_id: String,
        is_floppy: bool,
    },
    StartSwitchPcap(String),
    PickSwitchTftpRoot,
    PickSwitchNfsRoot,
}

/// Result returned by a native shell dialog back into [`AppController::apply`].
#[derive(Debug, Clone)]
pub enum DialogAnswer {
    Confirmed(bool),
    Path(Option<PathBuf>),
}

/// Side effect that only a native OS window system can perform.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Effect {
    Alert {
        title: String,
        body: String,
        is_error: bool,
    },
    Confirm {
        id: DialogId,
        title: String,
        body: String,
        confirm_label: String,
        destructive: bool,
    },
    PickFile {
        id: DialogId,
        title: String,
        initial_dir: Option<PathBuf>,
        filter_name: &'static str,
        extensions: &'static [&'static str],
    },
    PickFolder {
        id: DialogId,
        title: String,
        initial_dir: Option<PathBuf>,
    },
    SaveFile {
        id: DialogId,
        title: String,
        default_name: String,
        filter_name: &'static str,
        extensions: &'static [&'static str],
    },
    RevealPath(PathBuf),
    CopyText(String),
    SetCapture(bool),
    SetFullscreen(bool),
    ResizeWindowToDisplay {
        guest_w: u32,
        guest_h: u32,
    },
    OpenSubWindow(SubWindow),
    CloseSubWindow(SubWindow),
    ThemeChanged(ThemeMode),
    Quit,
}

/// Field value update submitted from a native Wizard or Settings shell window.
#[derive(Debug, Clone)]
pub enum FieldValue {
    Text(String),
    Index(usize),
    Uint(u32),
    Bool(bool),
    DimmSlot { slot: usize, mib: u32 },
}

/// Actions dispatched by a native OS shell into [`AppController::apply`].
#[derive(Debug, Clone)]
pub enum AppAction {
    SelectVm(String),
    SearchChanged(String),
    Command(CommandId),
    InsertMediaSlot(String),
    EjectMediaSlot(String),
    WindowFocusLost,
    WindowGeometryChanged(WindowGeometry),
    // Guest input while display is focused / captured
    RequestCapture(bool),
    KeyEvent {
        key: PhysicalKey,
        pressed: bool,
    },
    MouseMotion {
        dx: f64,
        dy: f64,
    },
    MouseButton {
        button: MouseButton,
        pressed: bool,
    },
    // Wizard sub-window
    WizardFieldChanged(FieldId, FieldValue),
    WizardBrowseRom,
    WizardBack,
    WizardNext,
    WizardFinish,
    WizardCancel,
    // Global Application Settings sub-window
    AppSettingsSelectCategory(AppSettingsCategory),
    AppSettingsFieldChanged(FieldId, FieldValue),
    AppSettingsBrowseField(FieldId),
    AppSettingsFieldAction(FieldActionId),
    AppSettingsSave,
    AppSettingsCancel,
    // Per-VM Settings sub-window
    SettingsSelectCategory(SettingsCategory),
    SettingsFieldChanged(FieldId, FieldValue),
    SettingsBrowseField(FieldId),
    SettingsFieldAction(FieldActionId),
    SettingsSave,
    SettingsCancel,
    // New Disk Image modal (nested over VM Settings)
    NewDiskFieldChanged(FieldId, FieldValue),
    NewDiskBrowsePath,
    NewDiskCreate,
    NewDiskCancel,
    // Snapshots sub-window
    SnapshotCreate {
        name: String,
        notes: String,
    },
    SnapshotRestore(String),
    SnapshotDelete(String),
    // Serial console tool panel
    SerialSendBytes(Vec<u8>),
    SerialClear,
    // Debug trace tool panel (live streaming)
    TraceSetFilter(TraceFilter),
    TraceTogglePause,
    TraceClear,
    TraceExport,
    // Workspace Dock interactions (persisted in library.toml)
    DockSelectTab {
        side: DockSide,
        panel: DockPanelId,
    },
    DockClosePanel(DockPanelId),
    DockMovePanel {
        panel: DockPanelId,
        target: DockDropTarget,
    },
    DockAttachFloating {
        panel: DockPanelId,
        side: Option<DockSide>,
    },
    DockResizeSide {
        side: DockSide,
        size_dip: u32,
    },
    DockFloatingGeometry {
        panel: DockPanelId,
        geometry: WindowGeometry,
    },
    // Dialog callback
    DialogResult(DialogId, DialogAnswer),
}

/// Read-only sidebar row model for the VM Library pane.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SidebarRow {
    pub slug: String,
    pub name: String,
    pub subtitle: String,
    pub active_detail: Option<String>,
    pub state: Option<VmState>,
    pub selected: bool,
}

/// Context-sensitive command bar button model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ToolbarItem {
    pub command: CommandId,
    pub label: &'static str,
    pub primary: bool,
    pub destructive: bool,
    pub dropdown: Vec<CommandId>,
    pub state: CommandState,
}

/// Functional class of a configured storage drive shown in the Summary card and dialogs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SummaryDriveKind {
    HardDisk,
    Optical,
    Floppy,
}

/// Single configured drive row displayed on the VM Summary card.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SummaryDrive {
    pub slot_id: String,
    pub slot_label: String,
    pub kind: SummaryDriveKind,
    pub media_name: String,
    pub detail: Option<String>,
    pub tone: StatusTone,
    pub has_media: bool,
}

/// Configured removable media drive presented as its own dynamic submenu under `Machine`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RemovableDriveInfo {
    pub slot_id: String,
    pub menu_label: String,
    pub media_name: Option<String>,
    pub insert_label: &'static str,
    pub eject_label: &'static str,
}

/// Summary page data shown on the right pane while the selected VM is powered off.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MachineSummary {
    pub slug: String,
    pub name: String,
    pub machine_name: String,
    pub machine_id: String,
    pub family_label: String,
    pub cpu_model: String,
    pub ram_mib: u32,
    pub dimm_mib: Vec<u32>,
    pub dimm_slots: usize,
    pub rom_display: String,
    pub rom_tone: StatusTone,
    pub rom_status_text: String,
    pub nvram_summary: String,
    pub pram_summary: String,
    pub display_summary: String,
    pub serial_summary: String,
    pub network_summary: String,
    pub mac_address: String,
    pub drives: Vec<SummaryDrive>,
    pub snapshot_count: usize,
    pub notes: String,
    pub preview_png: Option<PathBuf>,
}

/// Active guest display view model shown on the right pane while the selected VM is live.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LiveDisplayModel {
    pub slug: String,
    pub name: String,
    pub state: VmState,
    pub scale_mode: ScaleMode,
    pub filter_mode: FilterMode,
    pub captured: bool,
    pub resolution: Option<(u32, u32)>,
    pub virtual_ms: u64,
    pub mips_x10: u32,
}

/// What the right-hand workspace pane displays for the current selection.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RightPaneView {
    Welcome,
    Summary(Box<MachineSummary>),
    Display(LiveDisplayModel),
}

/// One hardware activity LED in the 86Box-style status bar.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StatusLed {
    pub label: &'static str,
    pub active: bool,
    pub tone: StatusTone,
    pub tooltip: String,
    pub on_click: Option<CommandId>,
}

/// Complete bottom status bar model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StatusBarModel {
    pub state: Option<VmState>,
    pub resolution: Option<(u32, u32)>,
    pub fps_x10: u32,
    pub virtual_ms: u64,
    pub speed_percent: u32,
    pub mips_x10: u32,
    pub captured: bool,
    pub message: String,
    pub leds: Vec<StatusLed>,
}

struct SettingsDraftState {
    profile: VmProfile,
    category: SettingsCategory,
}

struct AppSettingsDraftState {
    prefs: LibraryPrefs,
    category: AppSettingsCategory,
    selected_switch_idx: usize,
}

/// Root toolkit-agnostic VM Manager controller.
pub struct AppController {
    library: VmLibrary,
    runtime: VmRuntime,
    selected_slug: Option<String>,
    search_query: String,
    capture: InputCapture,
    fullscreen: bool,
    status_message: String,
    wizard: Option<WizardDraft>,
    app_settings: Option<AppSettingsDraftState>,
    settings: Option<SettingsDraftState>,
    new_disk: Option<NewDiskDraft>,
}

impl AppController {
    /// Opens the VM library at `root` and initializes the multi-VM runtime.
    pub fn new(root: PathBuf, wake: Arc<dyn WakeSink>) -> Result<Self, String> {
        let library = VmLibrary::open(root)?;
        let mut runtime = VmRuntime::new(wake);
        runtime.sync_switches(&library.prefs().switches);
        let selected_slug = library
            .prefs()
            .last_selected_vm
            .clone()
            .filter(|s| library.get(s).is_some())
            .or_else(|| library.vms().first().map(|v| v.slug.clone()));

        Ok(Self {
            library,
            runtime,
            selected_slug,
            search_query: String::new(),
            capture: InputCapture::default(),
            fullscreen: false,
            status_message: "Ready.".to_owned(),
            wizard: None,
            app_settings: None,
            settings: None,
            new_disk: None,
        })
    }

    pub fn theme_mode(&self) -> ThemeMode {
        self.library.prefs().theme
    }

    pub fn saved_window_geometry(&self) -> Option<WindowGeometry> {
        self.library.prefs().main_window
    }

    pub fn dock(&self) -> &DockLayoutState {
        &self.library.prefs().dock
    }

    pub fn selected_slug(&self) -> Option<&str> {
        self.selected_slug.as_deref()
    }

    pub fn selected_profile(&self) -> Option<&VmProfile> {
        let slug = self.selected_slug.as_deref()?;
        self.library.get(slug)
    }

    pub fn search_query(&self) -> &str {
        &self.search_query
    }

    pub fn is_fullscreen(&self) -> bool {
        self.fullscreen
    }

    pub fn is_captured(&self) -> bool {
        self.capture.is_captured()
    }

    pub fn needs_fast_tick(&self) -> bool {
        self.runtime.any_running() || self.runtime.any_gdb_active()
    }

    pub fn running_count(&self) -> usize {
        self.runtime.running_count()
    }

    /// Returns the active [`DisplayViewport`] for the currently selected VM (if live).
    pub fn selected_viewport(&self) -> Option<&DisplayViewport> {
        let slug = self.selected_slug.as_deref()?;
        self.runtime.live(slug)?.viewport.as_ref()
    }

    pub fn selected_live(&self) -> Option<&LiveVm> {
        let slug = self.selected_slug.as_deref()?;
        self.runtime.live(slug)
    }

    /// Returns the active trace filter for the selected VM (live filter when running,
    /// persisted `machine.toml` filter otherwise).
    pub fn selected_trace_filter(&self) -> TraceFilter {
        if let Some(live) = self.selected_live() {
            return live.trace_filter;
        }
        self.selected_profile()
            .map_or_else(TraceFilter::default, |p| p.debug.trace_filter())
    }

    pub fn selected_snapshots(&self) -> Vec<SnapshotEntry> {
        let Some(slug) = self.selected_slug.as_deref() else {
            return Vec::new();
        };
        self.library.list_snapshots(slug)
    }

    pub fn snapshot_preview_path(&self, snap_id: &str) -> Option<PathBuf> {
        let slug = self.selected_slug.as_deref()?;
        let path = self.library.snapshot_preview_path(slug, snap_id);
        path.is_file().then_some(path)
    }

    pub fn wizard_step(&self) -> Option<WizardStep> {
        self.wizard.as_ref().map(|w| w.step)
    }

    pub fn wizard_sections(&self) -> Vec<FormSection> {
        let Some(ref draft) = self.wizard else {
            return Vec::new();
        };
        forms::build_wizard_sections(draft, self.runtime.vmm().machine_catalog())
    }

    pub fn wizard_validation(&self) -> Option<FormValidation> {
        let draft = self.wizard.as_ref()?;
        Some(forms::validate_profile_draft(
            &draft.profile,
            None,
            self.runtime.vmm().machine_catalog(),
            self.runtime.vmm().device_catalog(),
        ))
    }

    pub fn app_settings_category(&self) -> Option<AppSettingsCategory> {
        self.app_settings.as_ref().map(|s| s.category)
    }

    pub fn app_settings_sections(&self) -> Vec<FormSection> {
        let Some(ref st) = self.app_settings else {
            return Vec::new();
        };
        let live_info = st
            .prefs
            .switches
            .get(st.selected_switch_idx)
            .and_then(|sw| self.runtime.switch_info(&sw.id));
        forms::build_app_settings_sections(
            &st.prefs,
            st.category,
            self.library.root(),
            st.selected_switch_idx,
            live_info.as_ref(),
        )
    }

    pub fn app_settings_validation(&self) -> Option<FormValidation> {
        let st = self.app_settings.as_ref()?;
        Some(forms::validate_app_settings_draft(&st.prefs))
    }

    pub fn settings_category(&self) -> Option<SettingsCategory> {
        self.settings.as_ref().map(|s| s.category)
    }

    pub fn settings_vm_name(&self) -> Option<&str> {
        self.settings.as_ref().map(|s| s.profile.vm.name.as_str())
    }

    pub fn settings_is_live(&self) -> bool {
        self.settings
            .as_ref()
            .is_some_and(|s| self.runtime.is_live(&s.profile.slug))
    }

    pub fn settings_sections(&self) -> Vec<FormSection> {
        let Some(ref st) = self.settings else {
            return Vec::new();
        };
        forms::build_settings_sections(
            &st.profile,
            st.category,
            self.runtime.is_live(&st.profile.slug),
            &self.library,
            self.runtime.vmm().machine_catalog(),
            self.runtime.vmm().device_catalog(),
        )
    }

    pub fn settings_validation(&self) -> Option<FormValidation> {
        let st = self.settings.as_ref()?;
        let vm_dir = self.library.vm_dir(&st.profile.slug);
        Some(forms::validate_profile_draft(
            &st.profile,
            Some(&vm_dir),
            self.runtime.vmm().machine_catalog(),
            self.runtime.vmm().device_catalog(),
        ))
    }

    pub fn new_disk_sections(&self) -> Vec<FormSection> {
        self.new_disk
            .as_ref()
            .map(forms::build_new_disk_sections)
            .unwrap_or_default()
    }

    pub fn new_disk_validation(&self) -> Option<FormValidation> {
        self.new_disk.as_ref().map(forms::validate_new_disk_draft)
    }

    /// Drains background VM events, serial streams, and GDB sockets; returns `(changed, effects)`.
    pub fn tick(&mut self) -> (bool, Vec<Effect>) {
        let mut effects = Vec::new();
        let summary = self.runtime.poll_all(&self.library);
        if let Some(msg) = summary.status_message {
            self.status_message = msg;
        }
        for (slug, slot_id) in summary.ejected_media {
            if let Some(mut profile) = self.library.get(&slug).cloned() {
                profile.set_storage_image(&slot_id, String::new());
                let _ = self.library.save_profile(&profile);
            }
            if let Some(ref mut st) = self.settings
                && st.profile.slug == slug
            {
                st.profile.set_storage_image(&slot_id, String::new());
            }
        }
        if self.capture.is_captured() && !self.selected_is_active_display() {
            self.release_capture_into(&mut effects);
        }
        if let Some(faulted) = summary.faulted_slug
            && self.selected_slug.as_deref() == Some(faulted.as_str())
        {
            if self.capture.is_captured() {
                self.release_capture_into(&mut effects);
            }
            let floating = self
                .library
                .prefs_mut()
                .dock
                .open_panel(DockPanelId::DebugTrace);
            let _ = self.library.save_prefs();
            if floating {
                effects.push(Effect::OpenSubWindow(SubWindow::DebugTrace));
            }
        }
        (summary.changed, effects)
    }

    /// Evaluates enablement and checked state for any [`CommandId`].
    pub fn command_state(&self, cmd: CommandId) -> CommandState {
        let sel_profile = self
            .selected_slug
            .as_deref()
            .and_then(|s| self.library.get(s));
        let sel_live = self
            .selected_slug
            .as_deref()
            .and_then(|s| self.runtime.live(s));
        let state = sel_live.map(|v| v.telemetry.state);
        let has_sel = sel_profile.is_some();
        let is_live = sel_live.is_some();

        let need_sel = if has_sel {
            Enabled::Yes
        } else {
            Enabled::No("Select a virtual machine first.")
        };
        let need_live = if is_live {
            Enabled::Yes
        } else {
            Enabled::No("Start the virtual machine first.")
        };

        let enabled = match cmd {
            CommandId::NewMachine
            | CommandId::OpenLibraryFolder
            | CommandId::OpenAppSettings
            | CommandId::Quit
            | CommandId::ScaleFit
            | CommandId::ScaleActual
            | CommandId::ScaleDouble
            | CommandId::ScaleStretch
            | CommandId::FilterLinear
            | CommandId::FilterNearest
            | CommandId::ToggleFullscreen
            | CommandId::ThemeSystem
            | CommandId::ThemeLight
            | CommandId::ThemeDark
            | CommandId::About => Enabled::Yes,

            CommandId::DuplicateMachine
            | CommandId::DeleteMachine
            | CommandId::OpenVmSettings
            | CommandId::RevealMachineFolder
            | CommandId::OpenSnapshots => need_sel,

            CommandId::PowerOn | CommandId::BootToOpenFirmware => {
                if !has_sel {
                    Enabled::No("Select a virtual machine first.")
                } else if matches!(state, None | Some(VmState::Stopped)) {
                    Enabled::Yes
                } else {
                    Enabled::No("Virtual machine is already powered on.")
                }
            }
            CommandId::Pause => {
                if state == Some(VmState::Running) {
                    Enabled::Yes
                } else {
                    Enabled::No("Virtual machine is not running.")
                }
            }
            CommandId::Resume => {
                if state == Some(VmState::Paused) {
                    Enabled::Yes
                } else {
                    Enabled::No("Virtual machine is not paused.")
                }
            }
            CommandId::SoftReset
            | CommandId::HardReset
            | CommandId::ResetToOpenFirmware
            | CommandId::PowerOff
            | CommandId::TapCmdOptOF
            | CommandId::TapCmdOptPR
            | CommandId::ToggleGdbServer
            | CommandId::OpenDebugTrace => need_live,
            CommandId::TapPowerKey => {
                if state == Some(VmState::Running) {
                    Enabled::Yes
                } else if !is_live {
                    Enabled::No("Start the virtual machine first.")
                } else {
                    Enabled::No("Resume the VM for Soft Power Off, or use Hard Power Off.")
                }
            }

            CommandId::SaveSnapshot => {
                if matches!(state, Some(VmState::Running | VmState::Paused)) {
                    Enabled::Yes
                } else {
                    Enabled::No("Start or pause the VM to capture a snapshot.")
                }
            }
            CommandId::Screenshot | CommandId::SizeWindowToDisplay => {
                if sel_live.is_some_and(|v| v.telemetry.display_resolution.is_some()) {
                    Enabled::Yes
                } else {
                    Enabled::No("No active guest video signal yet.")
                }
            }
            CommandId::OpenSerialConsole => {
                if sel_live.is_some_and(|v| v.serial_console.is_some()) {
                    Enabled::Yes
                } else if !is_live {
                    Enabled::No("Start the VM to open its serial console.")
                } else {
                    Enabled::No("Serial Port A is not configured for Built-in Console.")
                }
            }
            CommandId::InsertCdImage => {
                if sel_profile.and_then(VmProfile::first_cdrom_slot).is_some() {
                    Enabled::Yes
                } else if !has_sel {
                    Enabled::No("Select a virtual machine first.")
                } else {
                    Enabled::No("No CD-ROM drive configured on this VM.")
                }
            }
            CommandId::InsertFloppyImage => {
                if sel_profile.and_then(VmProfile::first_floppy_slot).is_some() {
                    Enabled::Yes
                } else if !has_sel {
                    Enabled::No("Select a virtual machine first.")
                } else {
                    Enabled::No("No floppy drive configured on this VM.")
                }
            }
            CommandId::EjectCd => {
                let cd_has_media = sel_profile.is_some_and(|p| {
                    p.first_cdrom_slot()
                        .is_some_and(|slot| !p.storage_image_raw(slot).trim().is_empty())
                });
                if cd_has_media {
                    Enabled::Yes
                } else if !has_sel {
                    Enabled::No("Select a virtual machine first.")
                } else {
                    Enabled::No("CD-ROM tray is already empty.")
                }
            }
        };

        let checked = match cmd {
            CommandId::ScaleFit => self.library.prefs().scale_mode == ScaleMode::Fit,
            CommandId::ScaleActual => self.library.prefs().scale_mode == ScaleMode::Actual,
            CommandId::ScaleDouble => self.library.prefs().scale_mode == ScaleMode::Double,
            CommandId::ScaleStretch => self.library.prefs().scale_mode == ScaleMode::Stretch,
            CommandId::FilterLinear => self.library.prefs().filter_mode == FilterMode::Linear,
            CommandId::FilterNearest => self.library.prefs().filter_mode == FilterMode::Nearest,
            CommandId::ToggleFullscreen => self.fullscreen,
            CommandId::ThemeSystem => self.library.prefs().theme == ThemeMode::System,
            CommandId::ThemeLight => self.library.prefs().theme == ThemeMode::Light,
            CommandId::ThemeDark => self.library.prefs().theme == ThemeMode::Dark,
            CommandId::ToggleGdbServer => sel_live.is_some_and(|v| v.gdb.is_some()),
            CommandId::OpenSerialConsole => self
                .library
                .prefs()
                .dock
                .is_open(DockPanelId::SerialConsole),
            CommandId::OpenDebugTrace => self.library.prefs().dock.is_open(DockPanelId::DebugTrace),
            _ => false,
        };

        CommandState { enabled, checked }
    }

    /// Returns filtered rows for the left VM Library sidebar.
    pub fn sidebar_rows(&self) -> Vec<SidebarRow> {
        let q = self.search_query.trim().to_lowercase();
        self.library
            .vms()
            .iter()
            .filter(|vm| {
                q.is_empty()
                    || vm.vm.name.to_lowercase().contains(&q)
                    || vm.hardware.machine_id.to_lowercase().contains(&q)
            })
            .map(|vm| {
                let machine_name = self
                    .runtime
                    .vmm()
                    .machine_catalog()
                    .get(&vm.hardware.machine_id)
                    .map_or(vm.hardware.machine_id.as_str(), |d| d.name);
                let live = self.runtime.live(&vm.slug);
                let active_detail = live.map(|l| {
                    let t = &l.telemetry;
                    if let Some((w, h)) = t.display_resolution {
                        format!("{w}x{h} · {}.{} MIPS", t.mips_x10 / 10, t.mips_x10 % 10)
                    } else {
                        format!("{} · {}.{} MIPS", t.state, t.mips_x10 / 10, t.mips_x10 % 10)
                    }
                });
                SidebarRow {
                    slug: vm.slug.clone(),
                    name: vm.vm.name.clone(),
                    subtitle: format!("{} MiB · {machine_name}", vm.hardware.total_ram_mib()),
                    active_detail,
                    state: live.map(|l| l.telemetry.state),
                    selected: self.selected_slug.as_deref() == Some(vm.slug.as_str()),
                }
            })
            .collect()
    }

    /// Builds the context-sensitive command bar (stopped vs running/paused actions).
    pub fn toolbar_items(&self) -> Vec<ToolbarItem> {
        let Some(slug) = self.selected_slug.as_deref() else {
            return vec![ToolbarItem {
                command: CommandId::NewMachine,
                label: "New Machine",
                primary: true,
                destructive: false,
                dropdown: Vec::new(),
                state: self.command_state(CommandId::NewMachine),
            }];
        };

        let state = self.runtime.state_of(slug);
        match state {
            None | Some(VmState::Stopped) => vec![
                ToolbarItem {
                    command: CommandId::PowerOn,
                    label: "Power On",
                    primary: true,
                    destructive: false,
                    dropdown: vec![CommandId::BootToOpenFirmware],
                    state: self.command_state(CommandId::PowerOn),
                },
                ToolbarItem {
                    command: CommandId::OpenVmSettings,
                    label: "VM Settings",
                    primary: false,
                    destructive: false,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::OpenVmSettings),
                },
                ToolbarItem {
                    command: CommandId::OpenSnapshots,
                    label: "Snapshots",
                    primary: false,
                    destructive: false,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::OpenSnapshots),
                },
                ToolbarItem {
                    command: CommandId::DuplicateMachine,
                    label: "Clone",
                    primary: false,
                    destructive: false,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::DuplicateMachine),
                },
                ToolbarItem {
                    command: CommandId::DeleteMachine,
                    label: "Delete",
                    primary: false,
                    destructive: true,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::DeleteMachine),
                },
            ],
            Some(VmState::Paused | VmState::Faulted) => vec![
                ToolbarItem {
                    command: CommandId::Resume,
                    label: "Resume",
                    primary: true,
                    destructive: false,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::Resume),
                },
                ToolbarItem {
                    command: CommandId::SoftReset,
                    label: "Reset",
                    primary: false,
                    destructive: false,
                    dropdown: vec![CommandId::HardReset, CommandId::ResetToOpenFirmware],
                    state: self.command_state(CommandId::SoftReset),
                },
                ToolbarItem {
                    command: CommandId::PowerOff,
                    label: "Hard Power Off",
                    primary: false,
                    destructive: true,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::PowerOff),
                },
                ToolbarItem {
                    command: CommandId::SaveSnapshot,
                    label: "Save Snapshot",
                    primary: false,
                    destructive: false,
                    dropdown: vec![CommandId::OpenSnapshots],
                    state: self.command_state(CommandId::SaveSnapshot),
                },
                ToolbarItem {
                    command: CommandId::OpenSerialConsole,
                    label: "Serial Console",
                    primary: false,
                    destructive: false,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::OpenSerialConsole),
                },
                ToolbarItem {
                    command: CommandId::OpenDebugTrace,
                    label: "Debug Trace",
                    primary: false,
                    destructive: false,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::OpenDebugTrace),
                },
            ],
            Some(_) => vec![
                ToolbarItem {
                    command: CommandId::Pause,
                    label: "Pause",
                    primary: false,
                    destructive: false,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::Pause),
                },
                ToolbarItem {
                    command: CommandId::SoftReset,
                    label: "Reset",
                    primary: false,
                    destructive: false,
                    dropdown: vec![CommandId::HardReset, CommandId::ResetToOpenFirmware],
                    state: self.command_state(CommandId::SoftReset),
                },
                ToolbarItem {
                    command: CommandId::TapPowerKey,
                    label: "Soft Power Off",
                    primary: false,
                    destructive: true,
                    dropdown: vec![CommandId::PowerOff],
                    state: self.command_state(CommandId::TapPowerKey),
                },
                ToolbarItem {
                    command: CommandId::SaveSnapshot,
                    label: "Save Snapshot",
                    primary: false,
                    destructive: false,
                    dropdown: vec![CommandId::OpenSnapshots],
                    state: self.command_state(CommandId::SaveSnapshot),
                },
                ToolbarItem {
                    command: CommandId::Screenshot,
                    label: "Screenshot",
                    primary: false,
                    destructive: false,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::Screenshot),
                },
                ToolbarItem {
                    command: CommandId::OpenSerialConsole,
                    label: "Serial Console",
                    primary: false,
                    destructive: false,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::OpenSerialConsole),
                },
                ToolbarItem {
                    command: CommandId::OpenDebugTrace,
                    label: "Debug Trace",
                    primary: false,
                    destructive: false,
                    dropdown: Vec::new(),
                    state: self.command_state(CommandId::OpenDebugTrace),
                },
            ],
        }
    }

    /// Returns what the right workspace pane should render (Welcome / Summary / Live Display).
    pub fn right_pane(&self) -> RightPaneView {
        let Some(slug) = self.selected_slug.as_deref() else {
            return RightPaneView::Welcome;
        };
        let Some(profile) = self.library.get(slug) else {
            return RightPaneView::Welcome;
        };

        if let Some(live) = self.runtime.live(slug)
            && live.telemetry.state != VmState::Stopped
        {
            return RightPaneView::Display(LiveDisplayModel {
                slug: slug.to_owned(),
                name: profile.vm.name.clone(),
                state: live.telemetry.state,
                scale_mode: self.library.prefs().scale_mode,
                filter_mode: self.library.prefs().filter_mode,
                captured: self.capture.is_captured(),
                resolution: live.telemetry.display_resolution,
                virtual_ms: live.telemetry.virtual_time.as_nanos() / 1_000_000,
                mips_x10: live.telemetry.mips_x10,
            });
        }

        let desc = self
            .runtime
            .vmm()
            .machine_catalog()
            .get(&profile.hardware.machine_id);
        let vm_dir = self.library.vm_dir(slug);
        let resolved_rom = profile.resolved_rom_path(&vm_dir);
        let rom_display = resolved_rom
            .as_deref()
            .and_then(|p| p.file_name())
            .and_then(|s| s.to_str())
            .map_or_else(|| "(not configured)".to_owned(), ToOwned::to_owned);

        let (rom_tone, rom_status_text) = match desc {
            Some(d) => match validate_rom_path(resolved_rom.as_deref(), d) {
                RomCheck::Valid { size_bytes } => (
                    StatusTone::Ok,
                    format!("Ready ({})", format_bytes(size_bytes as u64)),
                ),
                RomCheck::OptionalEmpty => (StatusTone::Neutral, "Optional".to_owned()),
                RomCheck::MissingRequired => {
                    (StatusTone::Warn, "Configure ROM in Settings".to_owned())
                }
                RomCheck::Error(msg) => (StatusTone::Error, msg),
            },
            None => (StatusTone::Error, "Unknown board".to_owned()),
        };

        let preview = self.library.preview_path(slug);
        RightPaneView::Summary(Box::new(MachineSummary {
            slug: slug.to_owned(),
            name: profile.vm.name.clone(),
            machine_name: desc.map_or_else(
                || profile.hardware.machine_id.clone(),
                |d| d.name.to_owned(),
            ),
            machine_id: profile.hardware.machine_id.clone(),
            family_label: desc.map_or_else(
                || "Unknown".to_owned(),
                |d| {
                    let fam = match d.family {
                        MachineFamily::OldWorld => "Old World",
                        MachineFamily::NewWorld => "New World",
                    };
                    format!("{} · {fam}", d.year)
                },
            ),
            cpu_model: {
                let model = profile.hardware.cpu_model.to_ascii_uppercase();
                match desc.filter(|d| !d.cpu.allowed_clocks.is_empty()) {
                    Some(d) => {
                        let mhz = profile
                            .hardware
                            .cpu_clock_mhz
                            .unwrap_or(d.cpu.default_clock_mhz);
                        format!("{model} · {mhz} MHz")
                    }
                    None => model,
                }
            },
            ram_mib: profile.hardware.total_ram_mib(),
            dimm_mib: profile.hardware.dimm_mib.clone(),
            dimm_slots: desc.map_or(profile.hardware.dimm_mib.len(), |d| d.memory.dimm_slots),
            rom_display,
            rom_tone,
            rom_status_text,
            nvram_summary: file_summary(&self.library.nvram_path(slug)),
            pram_summary: file_summary(&self.library.pram_path(slug)),
            display_summary: self.format_display_summary(profile),
            serial_summary: profile.devices.serial_a.backend.label().to_owned(),
            network_summary: self.format_network_summary(profile),
            mac_address: profile.devices.ethernet.mac_address.clone(),
            drives: build_summary_drives(profile, &vm_dir),
            snapshot_count: self.library.list_snapshots(slug).len(),
            notes: profile.vm.notes.clone(),
            preview_png: preview.is_file().then_some(preview),
        }))
    }

    /// Lists all configured removable media drives on the currently selected VM, ordered by slot
    /// attachment so the native menu bar can build one dynamic submenu per drive.
    pub fn selected_removable_drives(&self) -> Vec<RemovableDriveInfo> {
        let Some(profile) = self.selected_profile() else {
            return Vec::new();
        };
        let machine_desc = self
            .runtime
            .vmm()
            .machine_catalog()
            .get(&profile.hardware.machine_id);
        profile
            .hardware
            .slots
            .iter()
            .filter_map(|att| {
                let is_optical =
                    att.device_id == ATAPI_CDROM_ID.0 || att.device_id == SCSI_CDROM_ID.0;
                let is_floppy = att.device_id == FLOPPY_DRIVE_ID.0;
                if !is_optical && !is_floppy {
                    return None;
                }
                let slot_display = machine_desc
                    .and_then(|d| {
                        d.slots
                            .iter()
                            .find(|s| s.id == att.slot_id)
                            .map(|s| s.label)
                    })
                    .unwrap_or(att.slot_id.as_str());
                let raw = profile.storage_image_raw(&att.slot_id).trim();
                let media_name = if raw.is_empty() {
                    None
                } else {
                    Some(
                        Path::new(raw)
                            .file_name()
                            .and_then(|s| s.to_str())
                            .unwrap_or(raw)
                            .to_owned(),
                    )
                };
                if is_floppy {
                    Some(RemovableDriveInfo {
                        slot_id: att.slot_id.clone(),
                        menu_label: format!("Floppy ({slot_display})"),
                        media_name,
                        insert_label: "Insert &Floppy Image...",
                        eject_label: "&Eject Floppy",
                    })
                } else {
                    Some(RemovableDriveInfo {
                        slot_id: att.slot_id.clone(),
                        menu_label: format!("CD-ROM ({slot_display})"),
                        media_name,
                        insert_label: "Insert &Disc Image...",
                        eject_label: "&Eject Disc",
                    })
                }
            })
            .collect()
    }

    /// Builds the bottom status bar telemetry and 86Box-style LED cluster.
    pub fn status_bar(&self) -> StatusBarModel {
        let now = Instant::now();
        let live = self
            .selected_slug
            .as_deref()
            .and_then(|s| self.runtime.live(s));
        let (state, resolution, fps_x10, virtual_ms, speed_percent, mips_x10) = match live {
            Some(vm) => (
                Some(vm.telemetry.state),
                vm.telemetry.display_resolution,
                vm.telemetry.guest_fps_x10,
                vm.telemetry.virtual_time.as_nanos() / 1_000_000,
                vm.telemetry.speed_percent,
                vm.telemetry.mips_x10,
            ),
            None => (None, None, 0, 0, 0, 0),
        };

        let hdd_on = live.is_some_and(|v| v.hdd_led_active(now));
        let hdd_ops = live.map_or(0, |v| v.telemetry.hdd_io_ops);
        let cd_on = live.is_some_and(|v| v.cd_led_active(now));
        let cd_ops = live.map_or(0, |v| v.telemetry.cd_io_ops);
        let fdd_on = live.is_some_and(|v| v.fdd_led_active(now));
        let fdd_ops = live.map_or(0, |v| v.telemetry.fdd_io_ops);
        let net_on = live.is_some_and(|v| v.net_led_active(now));
        let net_ops = live.map_or(0, |v| v.telemetry.net_io_ops);
        let gdb_on = live.is_some_and(|v| v.gdb.is_some());
        let net_label = self
            .selected_profile()
            .map(|p| self.format_network_summary(p))
            .unwrap_or_else(|| "Not connected".to_owned());
        let has_cdrom = self
            .selected_profile()
            .and_then(VmProfile::first_cdrom_slot)
            .is_some();
        let has_floppy = self
            .selected_profile()
            .and_then(VmProfile::first_floppy_slot)
            .is_some();

        let leds = vec![
            StatusLed {
                label: "HDD",
                active: hdd_on,
                tone: if hdd_on {
                    StatusTone::Ok
                } else {
                    StatusTone::Neutral
                },
                tooltip: if live.is_some() {
                    format!("Hard disk activity ({hdd_ops} I/O ops)")
                } else {
                    "Hard disk drives (IDE / SCSI)".to_owned()
                },
                on_click: None,
            },
            StatusLed {
                label: "CD",
                active: cd_on,
                tone: if cd_on {
                    StatusTone::Ok
                } else {
                    StatusTone::Neutral
                },
                tooltip: if live.is_some() {
                    format!("Optical drive activity ({cd_ops} I/O ops)")
                } else {
                    "Optical drive (ATAPI / SCSI)".to_owned()
                },
                on_click: has_cdrom.then_some(CommandId::InsertCdImage),
            },
            StatusLed {
                label: "FDD",
                active: fdd_on,
                tone: if fdd_on {
                    StatusTone::Ok
                } else {
                    StatusTone::Neutral
                },
                tooltip: if live.is_some() {
                    format!("Floppy drive activity ({fdd_ops} I/O ops)")
                } else {
                    "Floppy disk drive".to_owned()
                },
                on_click: has_floppy.then_some(CommandId::InsertFloppyImage),
            },
            StatusLed {
                label: "NET",
                active: net_on,
                tone: if net_on {
                    StatusTone::Ok
                } else {
                    StatusTone::Neutral
                },
                tooltip: if live.is_some() {
                    format!("Ethernet: {net_label} ({net_ops} frames)")
                } else {
                    format!("Ethernet: {net_label}")
                },
                on_click: Some(CommandId::OpenVmSettings),
            },
            StatusLed {
                label: "GDB",
                active: gdb_on,
                tone: if gdb_on {
                    StatusTone::Ok
                } else {
                    StatusTone::Neutral
                },
                tooltip: if gdb_on {
                    "GDB server active — click to stop".to_owned()
                } else {
                    "GDB server stopped — click to start".to_owned()
                },
                on_click: Some(CommandId::ToggleGdbServer),
            },
        ];

        StatusBarModel {
            state,
            resolution,
            fps_x10,
            virtual_ms,
            speed_percent,
            mips_x10,
            captured: self.capture.is_captured(),
            message: self.status_message.clone(),
            leds,
        }
    }

    /// Processes one user/shell [`AppAction`] and returns OS side [`Effect`]s to carry out.
    pub fn apply(&mut self, action: AppAction) -> Vec<Effect> {
        let mut effects = Vec::new();
        match action {
            AppAction::SelectVm(slug) => {
                if self.selected_slug.as_deref() != Some(slug.as_str()) {
                    if self.capture.is_captured() {
                        self.release_capture_into(&mut effects);
                    }
                    if self.library.get(&slug).is_some() {
                        self.selected_slug = Some(slug.clone());
                        self.library.prefs_mut().last_selected_vm = Some(slug);
                        let _ = self.library.save_prefs();
                    }
                }
            }
            AppAction::SearchChanged(q) => {
                self.search_query = q;
            }
            AppAction::Command(cmd) => self.handle_command(cmd, &mut effects),
            AppAction::InsertMediaSlot(slot_id) => {
                if let Some(slug) = self.selected_slug.clone() {
                    self.open_insert_cd_dialog(slug, slot_id, &mut effects);
                }
            }
            AppAction::EjectMediaSlot(slot_id) => {
                if let Some(slug) = self.selected_slug.clone() {
                    self.eject_cd_slot(&slug, &slot_id, &mut effects);
                }
            }
            AppAction::WindowFocusLost => {
                if self.capture.is_captured() {
                    self.release_capture_into(&mut effects);
                }
            }
            AppAction::WindowGeometryChanged(geom) => {
                self.library.prefs_mut().main_window = Some(geom);
                let _ = self.library.save_prefs();
            }
            AppAction::RequestCapture(enable) => {
                if enable && !self.selected_is_active_display() {
                    return effects;
                }
                let released = self.capture.set_captured(enable);
                self.forward_input_events(released);
                effects.push(Effect::SetCapture(self.capture.is_captured()));
            }
            AppAction::KeyEvent { key, pressed } => match self.capture.on_key(key, pressed) {
                CaptureKeyAction::Forward(evs) => self.forward_input_events(evs),
                CaptureKeyAction::ReleaseCapture(evs) => {
                    self.forward_input_events(evs);
                    effects.push(Effect::SetCapture(false));
                }
            },
            AppAction::MouseMotion { dx, dy } => {
                if let Some(ev) = self.capture.on_mouse_motion(dx, dy) {
                    self.forward_input_events(vec![ev]);
                }
            }
            AppAction::MouseButton { button, pressed } => {
                if let Some(ev) = self.capture.on_mouse_button(button, pressed) {
                    self.forward_input_events(vec![ev]);
                }
            }
            AppAction::WizardFieldChanged(id, val) => self.apply_wizard_field(id, val),
            AppAction::WizardBrowseRom => {
                let initial_dir = self
                    .library
                    .prefs()
                    .recent_rom_dir
                    .as_deref()
                    .map(PathBuf::from);
                effects.push(Effect::PickFile {
                    id: DialogId::PickRomWizard,
                    title: "Select Macintosh Firmware ROM".to_owned(),
                    initial_dir,
                    filter_name: "ROM Images",
                    extensions: &["rom", "bin"],
                });
            }
            AppAction::WizardBack => {
                if let Some(ref mut w) = self.wizard
                    && let Some(prev) = w.step.prev()
                {
                    w.step = prev;
                }
            }
            AppAction::WizardNext => {
                if let Some(ref mut w) = self.wizard
                    && let Some(next) = w.step.next()
                {
                    w.step = next;
                }
            }
            AppAction::WizardFinish => self.finish_wizard(&mut effects),
            AppAction::WizardCancel => {
                self.wizard = None;
                effects.push(Effect::CloseSubWindow(SubWindow::NewMachineWizard));
            }
            AppAction::AppSettingsSelectCategory(cat) => {
                if let Some(ref mut st) = self.app_settings {
                    st.category = cat;
                }
            }
            AppAction::AppSettingsFieldChanged(id, val) => {
                self.apply_app_settings_field(id, val);
            }
            AppAction::AppSettingsBrowseField(id) => match id {
                FieldId::AppSwitchTftpRoot => {
                    let initial_dir = self
                        .app_settings
                        .as_ref()
                        .and_then(|st| st.prefs.switches.get(st.selected_switch_idx))
                        .map(|sw| sw.tftp_root.trim())
                        .filter(|p| !p.is_empty())
                        .map(PathBuf::from);
                    effects.push(Effect::PickFolder {
                        id: DialogId::PickSwitchTftpRoot,
                        title: "Select TFTP Root Directory".to_owned(),
                        initial_dir,
                    });
                }
                FieldId::AppSwitchNfsRoot => {
                    let initial_dir = self
                        .app_settings
                        .as_ref()
                        .and_then(|st| st.prefs.switches.get(st.selected_switch_idx))
                        .map(|sw| sw.nfs_root.trim())
                        .filter(|p| !p.is_empty())
                        .map(PathBuf::from);
                    effects.push(Effect::PickFolder {
                        id: DialogId::PickSwitchNfsRoot,
                        title: "Select NFS Root Directory".to_owned(),
                        initial_dir,
                    });
                }
                _ => {}
            },
            AppAction::AppSettingsFieldAction(act_id) => {
                self.handle_app_settings_field_action(act_id, &mut effects);
            }
            AppAction::AppSettingsSave => self.save_app_settings(&mut effects),
            AppAction::AppSettingsCancel => {
                self.app_settings = None;
                effects.push(Effect::CloseSubWindow(SubWindow::AppSettings));
            }
            AppAction::SettingsSelectCategory(cat) => {
                if let Some(ref mut st) = self.settings {
                    st.category = cat;
                }
            }
            AppAction::SettingsFieldChanged(id, val) => self.apply_settings_field(id, val),
            AppAction::SettingsBrowseField(id) => match id {
                FieldId::RomPath => {
                    let initial_dir = self
                        .library
                        .prefs()
                        .recent_rom_dir
                        .as_deref()
                        .map(PathBuf::from);
                    effects.push(Effect::PickFile {
                        id: DialogId::PickRomSettings,
                        title: "Select Macintosh Firmware ROM".to_owned(),
                        initial_dir,
                        filter_name: "ROM Images",
                        extensions: &["rom", "bin"],
                    });
                }
                FieldId::SerialALogPath => {
                    effects.push(Effect::SaveFile {
                        id: DialogId::PickSerialLogSettings,
                        title: "Select Serial Log File".to_owned(),
                        default_name: "serial-a.log".to_owned(),
                        filter_name: "Log Files",
                        extensions: &["log", "txt"],
                    });
                }
                FieldId::StorageImage(slot) => {
                    self.pick_settings_storage_image(slot, &mut effects);
                }
                FieldId::ExpansionParam(slot, param) => {
                    let initial_dir = self
                        .settings
                        .as_ref()
                        .map(|st| self.library.vm_dir(&st.profile.slug));
                    effects.push(Effect::PickFile {
                        id: DialogId::PickExpansionParam { slot, param },
                        title: "Select Expansion Device File".to_owned(),
                        initial_dir,
                        filter_name: "All Files",
                        extensions: &["*"],
                    });
                }
                _ => {}
            },
            AppAction::SettingsFieldAction(act_id) => {
                self.handle_settings_field_action(act_id, &mut effects);
            }
            AppAction::SettingsSave => self.save_settings(&mut effects),
            AppAction::SettingsCancel => {
                self.new_disk = None;
                self.settings = None;
                effects.push(Effect::CloseSubWindow(SubWindow::MachineSettings));
            }
            AppAction::NewDiskFieldChanged(id, val) => {
                if let Some(ref mut nd) = self.new_disk {
                    match (id, val) {
                        (FieldId::NewDiskPath, FieldValue::Text(p)) => nd.path = p,
                        (FieldId::NewDiskSizeMib, FieldValue::Uint(mib)) => nd.size_mib = mib,
                        _ => {}
                    }
                }
            }
            AppAction::NewDiskBrowsePath => {
                if let Some(ref nd) = self.new_disk {
                    let default_name = Path::new(nd.path.trim())
                        .file_name()
                        .and_then(|s| s.to_str())
                        .unwrap_or("disk.img")
                        .to_owned();
                    effects.push(Effect::SaveFile {
                        id: DialogId::PickNewDiskPath,
                        title: "Choose Disk Image Location".to_owned(),
                        default_name,
                        filter_name: "Disk Images",
                        extensions: &["img"],
                    });
                }
            }
            AppAction::NewDiskCreate => self.create_new_disk(&mut effects),
            AppAction::NewDiskCancel => {
                self.new_disk = None;
                effects.push(Effect::CloseSubWindow(SubWindow::NewDiskDialog));
            }
            AppAction::SnapshotCreate { name, notes } => {
                if let Some(slug) = self.selected_slug.clone() {
                    let parent = self
                        .library
                        .list_snapshots(&slug)
                        .first()
                        .map(|s| s.id.clone());
                    match self.runtime.save_snapshot(
                        &slug,
                        &self.library,
                        name.trim().to_owned(),
                        notes,
                        parent,
                    ) {
                        Ok(entry) => {
                            self.status_message = format!(
                                "Saved snapshot '{}' ({}).",
                                entry.name,
                                format_bytes(entry.size_bytes)
                            );
                        }
                        Err(err) => self.emit_error("Snapshot Failed", err, &mut effects),
                    }
                }
            }
            AppAction::SnapshotRestore(snap_id) => {
                if let Some(slug) = self.selected_slug.clone()
                    && let Some(profile) = self.library.get(&slug).cloned()
                {
                    match self
                        .runtime
                        .restore_snapshot(&profile, &self.library, &snap_id)
                    {
                        Ok(()) => {
                            self.status_message =
                                format!("Restored snapshot '{snap_id}' (VM paused).");
                        }
                        Err(err) => self.emit_error("Restore Failed", err, &mut effects),
                    }
                }
            }
            AppAction::SnapshotDelete(snap_id) => {
                if let Some(slug) = self.selected_slug.clone() {
                    match self.library.delete_snapshot(&slug, &snap_id) {
                        Ok(()) => {
                            self.status_message = format!("Deleted snapshot '{snap_id}'.");
                        }
                        Err(err) => self.emit_error("Delete Snapshot Failed", err, &mut effects),
                    }
                }
            }
            AppAction::SerialSendBytes(bytes) => {
                if let Some(slug) = self.selected_slug.as_deref()
                    && let Some(vm) = self.runtime.live(slug)
                    && let Some(ref serial) = vm.serial_console
                {
                    serial.send_bytes(&bytes);
                }
            }
            AppAction::SerialClear => {
                if let Some(slug) = self.selected_slug.as_deref()
                    && let Some(vm) = self.runtime.live_mut(slug)
                    && let Some(ref serial) = vm.serial_console
                {
                    serial.clear_output();
                    vm.serial_text_cache.clear();
                }
            }
            AppAction::TraceSetFilter(filter) => {
                if let Some(slug) = self.selected_slug.clone() {
                    self.runtime.apply_trace_filter(&slug, filter);
                    if let Some(mut profile) = self.library.get(&slug).cloned()
                        && profile.debug.trace_filter() != filter
                    {
                        profile.debug.set_trace_filter(filter);
                        let _ = self.library.save_profile(&profile);
                    }
                    if let Some(st) = &mut self.settings
                        && st.profile.slug == slug
                    {
                        st.profile.debug.set_trace_filter(filter);
                    }
                    self.status_message = "Updated trace filter.".to_owned();
                }
            }
            AppAction::TraceTogglePause => {
                if let Some(slug) = self.selected_slug.clone()
                    && let Some(paused) = self.runtime.toggle_trace_paused(&slug)
                {
                    self.status_message = if paused {
                        "Trace stream paused.".to_owned()
                    } else {
                        "Trace stream live.".to_owned()
                    };
                }
            }
            AppAction::TraceClear => {
                if let Some(slug) = self.selected_slug.clone() {
                    self.runtime.clear_trace(&slug);
                }
            }
            AppAction::TraceExport => {
                if let Some(slug) = self.selected_slug.clone() {
                    effects.push(Effect::SaveFile {
                        id: DialogId::ExportTrace(slug.clone()),
                        title: "Export Debug Trace".to_owned(),
                        default_name: format!("{slug}-trace.log"),
                        filter_name: "Log Files",
                        extensions: &["log", "txt"],
                    });
                }
            }
            AppAction::DockSelectTab { side, panel } => {
                self.library.prefs_mut().dock.select_tab(side, panel);
                let _ = self.library.save_prefs();
            }
            AppAction::DockClosePanel(panel) => {
                let was_floating = self.library.prefs().dock.is_floating(panel);
                self.library.prefs_mut().dock.close_panel(panel);
                let _ = self.library.save_prefs();
                if was_floating {
                    effects.push(Effect::CloseSubWindow(dock_panel_subwindow(panel)));
                }
            }
            AppAction::DockMovePanel { panel, target } => {
                let was_floating = self.library.prefs().dock.is_floating(panel);
                self.library.prefs_mut().dock.move_panel(panel, target);
                let _ = self.library.save_prefs();
                match target {
                    DockDropTarget::Float => {
                        effects.push(Effect::OpenSubWindow(dock_panel_subwindow(panel)));
                    }
                    DockDropTarget::DockSide(_) | DockDropTarget::TabMerge(_) => {
                        if was_floating {
                            effects.push(Effect::CloseSubWindow(dock_panel_subwindow(panel)));
                        }
                    }
                }
            }
            AppAction::DockAttachFloating { panel, side } => {
                self.library
                    .prefs_mut()
                    .dock
                    .dock_floating_panel(panel, side);
                let _ = self.library.save_prefs();
                effects.push(Effect::CloseSubWindow(dock_panel_subwindow(panel)));
            }
            AppAction::DockResizeSide { side, size_dip } => {
                self.library.prefs_mut().dock.resize_side(side, size_dip);
                let _ = self.library.save_prefs();
            }
            AppAction::DockFloatingGeometry { panel, geometry } => {
                self.library
                    .prefs_mut()
                    .dock
                    .set_floating_geometry(panel, geometry);
                let _ = self.library.save_prefs();
            }
            AppAction::DialogResult(id, answer) => {
                self.handle_dialog_result(id, answer, &mut effects);
            }
        }
        effects
    }

    /// Cleanly persists all active VM states, preferences, and joins all worker threads.
    pub fn shutdown(&mut self) {
        self.runtime.shutdown_all(&self.library);
        let _ = self.library.save_prefs();
    }

    fn handle_command(&mut self, cmd: CommandId, effects: &mut Vec<Effect>) {
        if !self.command_state(cmd).enabled.is_enabled() {
            return;
        }
        match cmd {
            CommandId::NewMachine => {
                self.wizard = Some(WizardDraft::new(self.runtime.vmm().machine_catalog()));
                effects.push(Effect::OpenSubWindow(SubWindow::NewMachineWizard));
            }
            CommandId::DuplicateMachine => {
                if let Some(slug) = self.selected_slug.clone()
                    && let Some(src) = self.library.get(&slug)
                {
                    let new_name = format!("{} Copy", src.vm.name);
                    match self.library.clone_vm(&slug, new_name) {
                        Ok(new_slug) => {
                            self.selected_slug = Some(new_slug.clone());
                            self.library.prefs_mut().last_selected_vm = Some(new_slug.clone());
                            let _ = self.library.save_prefs();
                            self.status_message = format!("Cloned VM as '{new_slug}'.");
                        }
                        Err(err) => self.emit_error("Clone Failed", err, effects),
                    }
                }
            }
            CommandId::DeleteMachine => {
                if let Some(slug) = self.selected_slug.clone()
                    && let Some(profile) = self.library.get(&slug)
                {
                    effects.push(Effect::Confirm {
                        id: DialogId::ConfirmDeleteVm(slug),
                        title: "Delete Virtual Machine".to_owned(),
                        body: format!(
                            "Permanently delete '{}' and its managed NVRAM, PRAM, and saved snapshots? External ROM files will not be deleted.",
                            profile.vm.name
                        ),
                        confirm_label: "Delete".to_owned(),
                        destructive: true,
                    });
                }
            }
            CommandId::OpenLibraryFolder => {
                effects.push(Effect::RevealPath(self.library.root().to_path_buf()));
            }
            CommandId::OpenAppSettings => {
                self.app_settings = Some(AppSettingsDraftState {
                    prefs: self.library.prefs().clone(),
                    category: AppSettingsCategory::General,
                    selected_switch_idx: 0,
                });
                effects.push(Effect::OpenSubWindow(SubWindow::AppSettings));
            }
            CommandId::OpenVmSettings => {
                if let Some(slug) = self.selected_slug.as_deref()
                    && let Some(profile) = self.library.get(slug).cloned()
                {
                    self.settings = Some(SettingsDraftState {
                        profile,
                        category: SettingsCategory::General,
                    });
                    effects.push(Effect::OpenSubWindow(SubWindow::MachineSettings));
                }
            }
            CommandId::RevealMachineFolder => {
                if let Some(slug) = self.selected_slug.as_deref() {
                    effects.push(Effect::RevealPath(self.library.vm_dir(slug)));
                }
            }
            CommandId::Quit => {
                self.shutdown();
                effects.push(Effect::Quit);
            }
            CommandId::PowerOn => self.start_selected(BootMode::Normal, effects),
            CommandId::BootToOpenFirmware => self.start_selected(BootMode::OpenFirmware, effects),
            CommandId::Pause => {
                if let Some(slug) = self.selected_slug.clone() {
                    if let Err(err) = self.runtime.pause(&slug) {
                        self.emit_error("Pause Failed", err, effects);
                    } else if self.capture.is_captured() {
                        self.release_capture_into(effects);
                    }
                }
            }
            CommandId::Resume => self.start_selected(BootMode::Normal, effects),
            CommandId::SoftReset => self.reset_selected(false, BootMode::Normal, effects),
            CommandId::HardReset => self.reset_selected(true, BootMode::Normal, effects),
            CommandId::ResetToOpenFirmware => {
                self.reset_selected(true, BootMode::OpenFirmware, effects);
            }
            CommandId::PowerOff => {
                if let Some(slug) = self.selected_slug.clone() {
                    if self.capture.is_captured() {
                        self.release_capture_into(effects);
                    }
                    match self.runtime.power_off(&slug, &self.library) {
                        Ok(()) => self.status_message = format!("Powered off '{slug}'."),
                        Err(err) => self.emit_error("Power Off Failed", err, effects),
                    }
                }
            }
            CommandId::TapCmdOptOF => {
                if let Some(slug) = self.selected_slug.clone() {
                    self.runtime.tap_chord(
                        &slug,
                        &[
                            HostKey::LeftCommand,
                            HostKey::LeftOption,
                            HostKey::O,
                            HostKey::F,
                        ],
                    );
                }
            }
            CommandId::TapCmdOptPR => {
                if let Some(slug) = self.selected_slug.clone() {
                    self.runtime.tap_chord(
                        &slug,
                        &[
                            HostKey::LeftCommand,
                            HostKey::LeftOption,
                            HostKey::P,
                            HostKey::R,
                        ],
                    );
                }
            }
            CommandId::TapPowerKey => {
                if let Some(slug) = self.selected_slug.clone() {
                    self.runtime.tap_chord(&slug, &[HostKey::Power]);
                    self.status_message = "Sent Soft Power Off (ADB Power Key).".to_owned();
                }
            }
            CommandId::SaveSnapshot => {
                if let Some(slug) = self.selected_slug.clone() {
                    let count = self.library.list_snapshots(&slug).len() + 1;
                    let parent = self
                        .library
                        .list_snapshots(&slug)
                        .first()
                        .map(|s| s.id.clone());
                    match self.runtime.save_snapshot(
                        &slug,
                        &self.library,
                        format!("Snapshot #{count}"),
                        String::new(),
                        parent,
                    ) {
                        Ok(entry) => {
                            self.status_message = format!(
                                "Saved '{}' ({}).",
                                entry.name,
                                format_bytes(entry.size_bytes)
                            );
                        }
                        Err(err) => self.emit_error("Save Snapshot Failed", err, effects),
                    }
                }
            }
            CommandId::OpenSnapshots => {
                effects.push(Effect::OpenSubWindow(SubWindow::Snapshots));
            }
            CommandId::Screenshot => {
                if let Some(slug) = self.selected_slug.clone() {
                    effects.push(Effect::SaveFile {
                        id: DialogId::SaveScreenshot(slug.clone()),
                        title: "Save Display Screenshot".to_owned(),
                        default_name: format!("{slug}-{}.png", now_unix_secs()),
                        filter_name: "PNG Image",
                        extensions: &["png"],
                    });
                }
            }
            CommandId::InsertCdImage => {
                if let Some(slug) = self.selected_slug.clone()
                    && let Some(slot_id) = self
                        .library
                        .get(&slug)
                        .and_then(VmProfile::first_cdrom_slot)
                        .map(str::to_owned)
                {
                    self.open_insert_cd_dialog(slug, slot_id, effects);
                }
            }
            CommandId::InsertFloppyImage => {
                if let Some(slug) = self.selected_slug.clone()
                    && let Some(slot_id) = self
                        .library
                        .get(&slug)
                        .and_then(VmProfile::first_floppy_slot)
                        .map(str::to_owned)
                {
                    self.open_insert_cd_dialog(slug, slot_id, effects);
                }
            }
            CommandId::EjectCd => {
                if let Some(slug) = self.selected_slug.clone()
                    && let Some(slot_id) = self
                        .library
                        .get(&slug)
                        .and_then(VmProfile::first_cdrom_slot)
                        .map(str::to_owned)
                {
                    self.eject_cd_slot(&slug, &slot_id, effects);
                }
            }
            CommandId::ScaleFit => self.update_display_prefs(|p| p.scale_mode = ScaleMode::Fit),
            CommandId::ScaleActual => {
                self.update_display_prefs(|p| p.scale_mode = ScaleMode::Actual);
            }
            CommandId::ScaleDouble => {
                self.update_display_prefs(|p| p.scale_mode = ScaleMode::Double);
            }
            CommandId::ScaleStretch => {
                self.update_display_prefs(|p| p.scale_mode = ScaleMode::Stretch);
            }
            CommandId::FilterLinear => {
                self.update_display_prefs(|p| p.filter_mode = FilterMode::Linear);
            }
            CommandId::FilterNearest => {
                self.update_display_prefs(|p| p.filter_mode = FilterMode::Nearest);
            }
            CommandId::ToggleFullscreen => {
                self.fullscreen = !self.fullscreen;
                effects.push(Effect::SetFullscreen(self.fullscreen));
            }
            CommandId::SizeWindowToDisplay => {
                if let Some(live) = self.selected_live()
                    && let Some((guest_w, guest_h)) = live.telemetry.display_resolution
                {
                    effects.push(Effect::ResizeWindowToDisplay { guest_w, guest_h });
                }
            }
            CommandId::ThemeSystem => self.set_theme(ThemeMode::System, effects),
            CommandId::ThemeLight => self.set_theme(ThemeMode::Light, effects),
            CommandId::ThemeDark => self.set_theme(ThemeMode::Dark, effects),
            CommandId::OpenSerialConsole => {
                self.toggle_dock_panel(DockPanelId::SerialConsole, effects);
            }
            CommandId::ToggleGdbServer => {
                if let Some(slug) = self.selected_slug.clone() {
                    let port = self.library.get(&slug).map_or(1234, |p| p.debug.gdb_port);
                    match self.runtime.toggle_gdb(&slug, port) {
                        Ok(true) => {
                            self.status_message =
                                format!("GDB server listening on 127.0.0.1:{port}.");
                        }
                        Ok(false) => self.status_message = "GDB server stopped.".to_owned(),
                        Err(err) => self.emit_error("GDB Server Error", err, effects),
                    }
                }
            }
            CommandId::OpenDebugTrace => {
                self.toggle_dock_panel(DockPanelId::DebugTrace, effects);
            }
            CommandId::About => {
                effects.push(Effect::Alert {
                    title: format!("RustyPPC {}", env!("CARGO_PKG_VERSION")),
                    body: "PowerPC Macintosh Emulator".to_owned(),
                    is_error: false,
                });
            }
        }
    }

    fn start_selected(&mut self, mode: BootMode, effects: &mut Vec<Effect>) {
        let Some(slug) = self.selected_slug.clone() else {
            return;
        };
        let Some(profile) = self.library.get(&slug).cloned() else {
            return;
        };
        match self.runtime.start_or_resume(&profile, &self.library, mode) {
            Ok(()) => {
                self.status_message = match mode {
                    BootMode::Normal => {
                        format!(
                            "'{}' running — click display to capture input.",
                            profile.vm.name
                        )
                    }
                    BootMode::OpenFirmware => format!(
                        "'{}' booting to Open Firmware (holding Cmd+Opt+O+F)...",
                        profile.vm.name
                    ),
                };
            }
            Err(err) => self.emit_error("Failed to Start VM", err, effects),
        }
    }

    fn reset_selected(&mut self, hard: bool, mode: BootMode, effects: &mut Vec<Effect>) {
        let Some(slug) = self.selected_slug.clone() else {
            return;
        };
        match self.runtime.reset(&slug, hard, mode) {
            Ok(()) => {
                self.status_message = match (hard, mode) {
                    (_, BootMode::OpenFirmware) => {
                        "Resetting into Open Firmware (holding Cmd+Opt+O+F)...".to_owned()
                    }
                    (true, BootMode::Normal) => "Hard reset complete.".to_owned(),
                    (false, BootMode::Normal) => "Soft reset asserted.".to_owned(),
                };
            }
            Err(err) => self.emit_error("Reset Failed", err, effects),
        }
    }

    fn set_theme(&mut self, mode: ThemeMode, effects: &mut Vec<Effect>) {
        self.library.prefs_mut().theme = mode;
        let _ = self.library.save_prefs();
        effects.push(Effect::ThemeChanged(mode));
    }

    fn update_display_prefs(&mut self, mutate: impl FnOnce(&mut LibraryPrefs)) {
        mutate(self.library.prefs_mut());
        let _ = self.library.save_prefs();
    }

    fn apply_app_settings_field(&mut self, id: FieldId, val: FieldValue) {
        let Some(ref mut st) = self.app_settings else {
            return;
        };
        match (id, val) {
            (FieldId::AppTheme, FieldValue::Index(idx)) => {
                if let Some(&mode) = ThemeMode::ALL.get(idx) {
                    st.prefs.theme = mode;
                }
            }
            (FieldId::ScaleMode, FieldValue::Index(idx)) => {
                if let Some(&mode) = ScaleMode::ALL.get(idx) {
                    st.prefs.scale_mode = mode;
                }
            }
            (FieldId::FilterMode, FieldValue::Index(idx)) => {
                if let Some(&mode) = FilterMode::ALL.get(idx) {
                    st.prefs.filter_mode = mode;
                }
            }
            (FieldId::AppSwitchSelect, FieldValue::Index(idx)) => {
                if idx < st.prefs.switches.len() {
                    st.selected_switch_idx = idx;
                }
            }
            (FieldId::AppSwitchName, FieldValue::Text(name)) => {
                if let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx) {
                    sw.name = name;
                }
            }
            (FieldId::AppSwitchMode, FieldValue::Index(idx)) => {
                if let Some(&mode) = StoredSwitchMode::ALL.get(idx)
                    && let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx)
                {
                    sw.mode = mode;
                }
            }
            (FieldId::AppSwitchGateway, FieldValue::Text(ip)) => {
                if let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx) {
                    sw.gateway_ip = ip;
                }
            }
            (FieldId::AppSwitchPrefixLen, FieldValue::Uint(prefix)) => {
                if let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx) {
                    sw.prefix_len = prefix.clamp(8, 30) as u8;
                }
            }
            (FieldId::AppSwitchDhcpEnabled, FieldValue::Bool(enabled)) => {
                if let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx) {
                    sw.dhcp_enabled = enabled;
                }
            }
            (FieldId::AppSwitchDhcpStart, FieldValue::Text(ip)) => {
                if let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx) {
                    sw.dhcp_start = ip;
                }
            }
            (FieldId::AppSwitchDhcpEnd, FieldValue::Text(ip)) => {
                if let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx) {
                    sw.dhcp_end = ip;
                }
            }
            (FieldId::AppSwitchTftpRoot, FieldValue::Text(dir)) => {
                if let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx) {
                    sw.tftp_root = dir;
                }
            }
            (FieldId::AppSwitchBootFile, FieldValue::Text(file)) => {
                if let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx) {
                    sw.boot_file = file;
                }
            }
            (FieldId::AppSwitchNfsRoot, FieldValue::Text(dir)) => {
                if let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx) {
                    sw.nfs_root = dir;
                }
            }
            (FieldId::AppSwitchNfsExport, FieldValue::Text(export)) => {
                if let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx) {
                    sw.nfs_export = export;
                }
            }
            _ => {}
        }
    }

    fn handle_app_settings_field_action(&mut self, act: FieldActionId, effects: &mut Vec<Effect>) {
        match act {
            FieldActionId::OpenLibraryFolder => {
                effects.push(Effect::RevealPath(self.library.root().to_path_buf()));
            }
            FieldActionId::AddVirtualSwitch => {
                let Some(ref mut st) = self.app_settings else {
                    return;
                };
                let mut n = st.prefs.switches.len() + 1;
                let id = loop {
                    let candidate = format!("switch-{n}");
                    if !st.prefs.switches.iter().any(|s| s.id == candidate) {
                        break candidate;
                    }
                    n += 1;
                };
                let octet = ((n as u8).saturating_add(2)).clamp(3, 250);
                st.prefs.switches.push(StoredVirtualSwitch {
                    id,
                    name: format!("Virtual Switch {n}"),
                    mode: StoredSwitchMode::Internal,
                    gateway_ip: format!("10.0.{octet}.1"),
                    prefix_len: 24,
                    dhcp_enabled: true,
                    dhcp_start: format!("10.0.{octet}.10"),
                    dhcp_end: format!("10.0.{octet}.200"),
                    tftp_root: String::new(),
                    boot_file: String::new(),
                    nfs_root: String::new(),
                    nfs_export: "/export".to_owned(),
                });
                st.selected_switch_idx = st.prefs.switches.len() - 1;
            }
            FieldActionId::DeleteVirtualSwitch => {
                let Some(ref mut st) = self.app_settings else {
                    return;
                };
                if st.prefs.switches.len() <= 1 {
                    return;
                }
                let Some(sw_id) = st
                    .prefs
                    .switches
                    .get(st.selected_switch_idx)
                    .map(|s| s.id.clone())
                else {
                    return;
                };
                if self
                    .runtime
                    .switch_info(&sw_id)
                    .is_some_and(|info| !info.ports.is_empty())
                {
                    self.emit_error(
                        "Switch In Use",
                        "Disconnect attached VMs before deleting this virtual switch.".to_owned(),
                        effects,
                    );
                    return;
                }
                st.prefs.switches.remove(st.selected_switch_idx);
                if st.selected_switch_idx >= st.prefs.switches.len() {
                    st.selected_switch_idx = st.prefs.switches.len().saturating_sub(1);
                }
            }
            FieldActionId::StartSwitchPcap => {
                let Some(sw_id) = self
                    .app_settings
                    .as_ref()
                    .and_then(|st| st.prefs.switches.get(st.selected_switch_idx))
                    .map(|s| s.id.clone())
                else {
                    return;
                };
                effects.push(Effect::SaveFile {
                    id: DialogId::StartSwitchPcap(sw_id.clone()),
                    title: "Start Switch SPAN Packet Capture".to_owned(),
                    default_name: format!("{sw_id}.pcap"),
                    filter_name: "Packet Capture",
                    extensions: &["pcap"],
                });
            }
            FieldActionId::StopSwitchPcap => {
                let Some(sw_id) = self
                    .app_settings
                    .as_ref()
                    .and_then(|st| st.prefs.switches.get(st.selected_switch_idx))
                    .map(|s| s.id.clone())
                else {
                    return;
                };
                match self.runtime.stop_switch_pcap(&sw_id) {
                    Ok(()) => {
                        self.status_message = format!("Stopped packet capture on '{sw_id}'.");
                    }
                    Err(err) => self.emit_error("Stop Capture Failed", err, effects),
                }
            }
            _ => {}
        }
    }

    fn save_app_settings(&mut self, effects: &mut Vec<Effect>) {
        let Some(st) = self.app_settings.take() else {
            return;
        };
        let validation = forms::validate_app_settings_draft(&st.prefs);
        if !validation.can_submit {
            self.app_settings = Some(st);
            self.emit_error("Invalid Settings", validation.message, effects);
            return;
        }
        let prev_theme = self.library.prefs().theme;
        {
            let prefs = self.library.prefs_mut();
            prefs.theme = st.prefs.theme;
            prefs.scale_mode = st.prefs.scale_mode;
            prefs.filter_mode = st.prefs.filter_mode;
            prefs.switches = st.prefs.switches.clone();
        }
        match self.library.save_prefs() {
            Ok(()) => {
                self.runtime.sync_switches(&self.library.prefs().switches);
                if st.prefs.theme != prev_theme {
                    effects.push(Effect::ThemeChanged(st.prefs.theme));
                }
                self.status_message = "Saved application settings.".to_owned();
                effects.push(Effect::CloseSubWindow(SubWindow::AppSettings));
            }
            Err(err) => {
                self.app_settings = Some(st);
                self.emit_error("Save Settings Failed", err, effects);
            }
        }
    }

    fn apply_wizard_field(&mut self, id: FieldId, val: FieldValue) {
        let Some(ref mut w) = self.wizard else {
            return;
        };
        let catalog = self.runtime.vmm().machine_catalog();
        match (id, val) {
            (FieldId::MachineBoard, FieldValue::Index(idx)) => {
                if let Some(desc) = catalog.iter().nth(idx) {
                    w.profile.hardware.machine_id = desc.id.0.to_owned();
                    if let Some(&cpu) = desc.cpu.allowed_models.first() {
                        w.profile.hardware.cpu_model = cpu.to_owned();
                    }
                    w.profile.hardware.cpu_clock_mhz =
                        (!desc.cpu.allowed_clocks.is_empty()).then_some(desc.cpu.default_clock_mhz);
                    let target_mib = w
                        .profile
                        .hardware
                        .total_ram_mib()
                        .clamp(desc.memory.min_total_mib, desc.memory.max_total_mib);
                    if let Ok(dimms) = split_dimms_for_ram(target_mib, &desc.memory) {
                        w.profile.hardware.dimm_mib = dimms;
                    }
                    w.profile.hardware.slots = default_storage_slots(desc);
                    w.profile.vm.name = desc.name.to_owned();
                }
            }
            (FieldId::CpuModel, FieldValue::Index(idx)) => {
                if let Some(desc) = catalog.get(&w.profile.hardware.machine_id)
                    && let Some(&cpu) = desc.cpu.allowed_models.get(idx)
                {
                    w.profile.hardware.cpu_model = cpu.to_owned();
                }
            }
            (FieldId::CpuClockMhz, FieldValue::Index(idx)) => {
                if let Some(desc) = catalog.get(&w.profile.hardware.machine_id)
                    && let Some(opt) = desc.cpu.allowed_clocks.get(idx)
                {
                    w.profile.hardware.cpu_clock_mhz = Some(opt.mhz);
                }
            }
            (FieldId::DimmSlots, FieldValue::DimmSlot { slot, mib }) => {
                if let Some(desc) = catalog.get(&w.profile.hardware.machine_id)
                    && slot < desc.memory.dimm_slots
                {
                    if w.profile.hardware.dimm_mib.len() < desc.memory.dimm_slots {
                        w.profile
                            .hardware
                            .dimm_mib
                            .resize(desc.memory.dimm_slots, 0);
                    }
                    w.profile.hardware.dimm_mib[slot] = mib;
                }
            }
            (FieldId::RomPath, FieldValue::Text(path)) => {
                w.profile.firmware.rom_path = path;
            }
            (FieldId::VmName, FieldValue::Text(name)) => {
                w.profile.vm.name = name;
            }
            (FieldId::VmNotes, FieldValue::Text(notes)) => {
                w.profile.vm.notes = notes;
            }
            _ => {}
        }
    }

    fn finish_wizard(&mut self, effects: &mut Vec<Effect>) {
        let Some(draft) = self.wizard.as_ref() else {
            return;
        };
        let validation = forms::validate_profile_draft(
            &draft.profile,
            None,
            self.runtime.vmm().machine_catalog(),
            self.runtime.vmm().device_catalog(),
        );
        if !validation.can_submit {
            self.emit_error("Invalid Configuration", validation.message, effects);
            return;
        }
        let mut profile = draft.profile.clone();
        profile.vm.name = profile.vm.name.trim().to_owned();

        if !profile.firmware.rom_path.trim().is_empty()
            && let Some(parent) = Path::new(profile.firmware.rom_path.trim()).parent()
        {
            self.library.prefs_mut().recent_rom_dir = Some(parent.display().to_string());
            let _ = self.library.save_prefs();
        }

        match self.library.create_vm(profile) {
            Ok(slug) => {
                self.wizard = None;
                self.selected_slug = Some(slug.clone());
                self.library.prefs_mut().last_selected_vm = Some(slug.clone());
                let _ = self.library.save_prefs();
                self.status_message = format!("Created virtual machine '{slug}'.");
                effects.push(Effect::CloseSubWindow(SubWindow::NewMachineWizard));
            }
            Err(err) => self.emit_error("Create VM Failed", err, effects),
        }
    }

    fn apply_settings_field(&mut self, id: FieldId, val: FieldValue) {
        let Some(ref mut st) = self.settings else {
            return;
        };
        let catalog = self.runtime.vmm().machine_catalog();
        match (id, val) {
            (FieldId::VmName, FieldValue::Text(s)) => st.profile.vm.name = s,
            (FieldId::VmNotes, FieldValue::Text(s)) => st.profile.vm.notes = s,
            (FieldId::CpuModel, FieldValue::Index(idx)) => {
                if let Some(desc) = catalog.get(&st.profile.hardware.machine_id)
                    && let Some(&cpu) = desc.cpu.allowed_models.get(idx)
                {
                    st.profile.hardware.cpu_model = cpu.to_owned();
                }
            }
            (FieldId::CpuClockMhz, FieldValue::Index(idx)) => {
                if let Some(desc) = catalog.get(&st.profile.hardware.machine_id)
                    && let Some(opt) = desc.cpu.allowed_clocks.get(idx)
                {
                    st.profile.hardware.cpu_clock_mhz = Some(opt.mhz);
                }
            }
            (FieldId::CpuEngine, FieldValue::Index(idx)) => {
                st.profile.hardware.cpu_engine = if idx == 1 {
                    "interpreter".to_owned()
                } else {
                    "jit".to_owned()
                };
            }
            (FieldId::RtcClock, FieldValue::Index(idx)) => {
                st.profile.hardware.rtc_clock = if idx == 1 {
                    "local".to_owned()
                } else {
                    "utc".to_owned()
                };
            }
            (FieldId::DimmSlots, FieldValue::DimmSlot { slot, mib }) => {
                if let Some(desc) = catalog.get(&st.profile.hardware.machine_id)
                    && slot < desc.memory.dimm_slots
                {
                    if st.profile.hardware.dimm_mib.len() < desc.memory.dimm_slots {
                        st.profile
                            .hardware
                            .dimm_mib
                            .resize(desc.memory.dimm_slots, 0);
                    }
                    st.profile.hardware.dimm_mib[slot] = mib;
                }
            }
            (FieldId::RomPath, FieldValue::Text(s)) => st.profile.firmware.rom_path = s,
            (FieldId::SerialABackend, FieldValue::Index(idx)) => {
                if let Some(&kind) = SerialBackendKind::ALL.get(idx) {
                    st.profile.devices.serial_a.backend = kind;
                }
            }
            (FieldId::SerialATcpPort, FieldValue::Uint(port)) => {
                st.profile.devices.serial_a.tcp_port = port.clamp(1024, 65535) as u16;
            }
            (FieldId::SerialALogPath, FieldValue::Text(path)) => {
                st.profile.devices.serial_a.log_path = path;
            }
            (FieldId::OnboardVideoVram, FieldValue::Index(idx)) => {
                if let Some(desc) = catalog.get(&st.profile.hardware.machine_id)
                    && let Some((slot, dev)) =
                        forms::onboard_video_device(desc, self.runtime.vmm().device_catalog())
                    && let Some((values, _)) = forms::enum_param_choices(dev, "vram_mib")
                    && let Some(&val) = values.get(idx)
                {
                    st.profile
                        .set_slot_text_param(slot.id, dev.id.0, "vram_mib", val.to_owned());
                }
            }
            (FieldId::OnboardVideoMonitor, FieldValue::Index(idx)) => {
                if let Some(desc) = catalog.get(&st.profile.hardware.machine_id)
                    && let Some((slot, dev)) =
                        forms::onboard_video_device(desc, self.runtime.vmm().device_catalog())
                    && let Some((values, _)) = forms::enum_param_choices(dev, "monitor")
                    && let Some(&val) = values.get(idx)
                {
                    st.profile
                        .set_slot_text_param(slot.id, dev.id.0, "monitor", val.to_owned());
                }
            }
            (FieldId::EthSwitch, FieldValue::Index(idx)) => {
                st.profile.devices.ethernet.switch_id = if idx == 0 {
                    None
                } else {
                    self.library
                        .prefs()
                        .switches
                        .get(idx - 1)
                        .map(|s| s.id.clone())
                };
            }
            (FieldId::EthConnected, FieldValue::Bool(connected)) => {
                st.profile.devices.ethernet.connected = connected;
            }
            (FieldId::EthMac, FieldValue::Text(mac)) => {
                st.profile.devices.ethernet.mac_address = mac;
            }
            (FieldId::FastIdle, FieldValue::Bool(b)) => st.profile.debug.fast_idle = b,
            (FieldId::GdbPort, FieldValue::Uint(port)) => {
                st.profile.debug.gdb_port = port.clamp(1024, 65535) as u16;
            }
            (FieldId::StorageDevice(slot), FieldValue::Index(idx)) => {
                if let Some(desc) = self
                    .runtime
                    .vmm()
                    .machine_catalog()
                    .get(&st.profile.hardware.machine_id)
                    && let Some(slot_desc) = forms::storage_slots(desc).get(usize::from(slot))
                {
                    if slot_desc.bus == BusKind::FLOPPY {
                        match idx {
                            0 => st.profile.set_storage_slot(
                                slot_desc.id,
                                None,
                                String::new(),
                                false,
                            ),
                            1 => {
                                let existing =
                                    st.profile.storage_image_raw(slot_desc.id).to_owned();
                                st.profile.set_storage_slot(
                                    slot_desc.id,
                                    Some(FLOPPY_DRIVE_ID.0),
                                    existing,
                                    false,
                                );
                            }
                            _ => {}
                        }
                    } else {
                        let (disk_id, cd_id) = if slot_desc.bus == BusKind::SCSI {
                            (SCSI_DISK_ID.0, SCSI_CDROM_ID.0)
                        } else {
                            (ATA_DISK_ID.0, ATAPI_CDROM_ID.0)
                        };
                        match idx {
                            0 => st.profile.set_storage_slot(
                                slot_desc.id,
                                None,
                                String::new(),
                                false,
                            ),
                            1 => {
                                let existing =
                                    st.profile.storage_image_raw(slot_desc.id).to_owned();
                                st.profile.set_storage_slot(
                                    slot_desc.id,
                                    Some(disk_id),
                                    existing,
                                    false,
                                );
                            }
                            2 => {
                                let existing =
                                    st.profile.storage_image_raw(slot_desc.id).to_owned();
                                st.profile.set_storage_slot(
                                    slot_desc.id,
                                    Some(cd_id),
                                    existing,
                                    true,
                                );
                            }
                            _ => {}
                        }
                    }
                }
            }
            (FieldId::StorageImage(slot), FieldValue::Text(path)) => {
                if let Some(desc) = self
                    .runtime
                    .vmm()
                    .machine_catalog()
                    .get(&st.profile.hardware.machine_id)
                    && let Some(slot_desc) = forms::storage_slots(desc).get(usize::from(slot))
                {
                    st.profile.set_storage_image(slot_desc.id, path);
                }
            }
            (FieldId::StorageReadOnly(slot), FieldValue::Bool(ro)) => {
                if let Some(desc) = self
                    .runtime
                    .vmm()
                    .machine_catalog()
                    .get(&st.profile.hardware.machine_id)
                    && let Some(slot_desc) = forms::storage_slots(desc).get(usize::from(slot))
                    && let Some(dev_id) = st
                        .profile
                        .slot_attachment(slot_desc.id)
                        .map(|s| s.device_id.clone())
                {
                    let img = st.profile.storage_image_raw(slot_desc.id).to_owned();
                    st.profile
                        .set_storage_slot(slot_desc.id, Some(&dev_id), img, ro);
                }
            }
            (FieldId::ExpansionDevice(slot), FieldValue::Index(idx)) => {
                let devices = self.runtime.vmm().device_catalog();
                if let Some(desc) = catalog.get(&st.profile.hardware.machine_id)
                    && let Some(slot_desc) = forms::expansion_slots(desc).get(usize::from(slot))
                {
                    let compat =
                        devices.compatible_for_slot(slot_desc.bus, slot_desc.allowed_categories);
                    let selected = idx.checked_sub(1).and_then(|i| compat.get(i).copied());
                    st.profile.set_expansion_slot(slot_desc.id, selected);
                }
            }
            (FieldId::ExpansionParam(slot, param_idx), val) => {
                let devices = self.runtime.vmm().device_catalog();
                if let Some(desc) = catalog.get(&st.profile.hardware.machine_id)
                    && let Some(slot_desc) = forms::expansion_slots(desc).get(usize::from(slot))
                    && let Some(att) = st.profile.slot_attachment(slot_desc.id)
                    && let Some(dev) = devices.get(&att.device_id)
                    && let Some(param) = dev.params.get(usize::from(param_idx))
                {
                    let updated = match (param.kind, val) {
                        (ParamKind::Bool, FieldValue::Bool(b)) => Some(StoredParamValue::Bool(b)),
                        (ParamKind::Int { min, max }, FieldValue::Uint(n)) => {
                            Some(StoredParamValue::Int(i64::from(n).clamp(min, max)))
                        }
                        (ParamKind::Int { min, max }, FieldValue::Text(s)) => s
                            .trim()
                            .parse::<i64>()
                            .ok()
                            .map(|n| StoredParamValue::Int(n.clamp(min, max))),
                        (ParamKind::Enum(values), FieldValue::Index(idx)) => values
                            .get(idx)
                            .map(|&v| StoredParamValue::Text(v.to_owned())),
                        (ParamKind::String | ParamKind::Path, FieldValue::Text(s)) => {
                            Some(StoredParamValue::Text(s))
                        }
                        _ => None,
                    };
                    if let Some(stored) = updated {
                        st.profile.set_slot_param(slot_desc.id, param.key, stored);
                    }
                }
            }
            _ => {}
        }
    }

    fn handle_settings_field_action(&mut self, act: FieldActionId, effects: &mut Vec<Effect>) {
        let Some(ref st) = self.settings else {
            return;
        };
        let slug = st.profile.slug.clone();
        match act {
            FieldActionId::ResetNvram => {
                let _ = fs::remove_file(self.library.nvram_path(&slug));
                self.status_message = "NVRAM reset to factory blank.".to_owned();
            }
            FieldActionId::ResetPram => {
                let _ = fs::remove_file(self.library.pram_path(&slug));
                self.status_message = "PRAM reset to factory blank.".to_owned();
            }
            FieldActionId::ImportNvram => effects.push(Effect::PickFile {
                id: DialogId::ImportNvram(slug),
                title: "Import NVRAM Image".to_owned(),
                initial_dir: None,
                filter_name: "Binary Images",
                extensions: &["bin", "nvram"],
            }),
            FieldActionId::ExportNvram => effects.push(Effect::SaveFile {
                id: DialogId::ExportNvram(slug.clone()),
                title: "Export NVRAM Image".to_owned(),
                default_name: format!("{slug}-nvram.bin"),
                filter_name: "Binary Images",
                extensions: &["bin"],
            }),
            FieldActionId::ImportPram => effects.push(Effect::PickFile {
                id: DialogId::ImportPram(slug),
                title: "Import PRAM Image".to_owned(),
                initial_dir: None,
                filter_name: "Binary Images",
                extensions: &["bin", "pram"],
            }),
            FieldActionId::ExportPram => effects.push(Effect::SaveFile {
                id: DialogId::ExportPram(slug.clone()),
                title: "Export PRAM Image".to_owned(),
                default_name: format!("{slug}-pram.bin"),
                filter_name: "Binary Images",
                extensions: &["bin"],
            }),
            FieldActionId::NewDiskImage(slot) => {
                if let Some((slot_id, slot_label)) = self.settings_storage_slot_info(slot) {
                    let default_path = self
                        .library
                        .vm_dir(&slug)
                        .join(format!("{slug}-{slot_id}.img"));
                    self.new_disk = Some(NewDiskDraft {
                        slot,
                        slot_label,
                        path: default_path.display().to_string(),
                        size_mib: 2048,
                    });
                    effects.push(Effect::OpenSubWindow(SubWindow::NewDiskDialog));
                }
            }
            FieldActionId::NewFloppyImage(slot) => {
                effects.push(Effect::SaveFile {
                    id: DialogId::CreateFloppyImage { slot },
                    title: "Create 1.44 MB Floppy Image".to_owned(),
                    default_name: format!("{slug}-floppy.img"),
                    filter_name: "Floppy Images",
                    extensions: &["img", "dsk", "flp"],
                });
            }
            FieldActionId::EjectDiscImage(slot) => {
                if let Some(slot_id) = self.settings_ide_slot_id(slot) {
                    if let Some(ref mut st) = self.settings {
                        st.profile.set_storage_image(&slot_id, String::new());
                    }
                    if self.runtime.is_live(&slug) {
                        self.eject_cd_slot(&slug, &slot_id, effects);
                    }
                }
            }
            FieldActionId::GenerateMacAddress => {
                let mut existing: Vec<String> = self
                    .library
                    .vms()
                    .iter()
                    .map(|v| v.devices.ethernet.mac_address.clone())
                    .collect();
                if let Some(ref st) = self.settings {
                    existing.push(st.profile.devices.ethernet.mac_address.clone());
                }
                let next = generate_unique_mac(&existing);
                if let Some(ref mut st) = self.settings {
                    st.profile.devices.ethernet.mac_address = next;
                }
            }
            FieldActionId::OpenLibraryFolder => {
                effects.push(Effect::RevealPath(self.library.root().to_path_buf()));
            }
            FieldActionId::AddVirtualSwitch
            | FieldActionId::DeleteVirtualSwitch
            | FieldActionId::StartSwitchPcap
            | FieldActionId::StopSwitchPcap => {}
        }
    }

    fn save_settings(&mut self, effects: &mut Vec<Effect>) {
        let Some(ref st) = self.settings else {
            return;
        };
        let vm_dir = self.library.vm_dir(&st.profile.slug);
        let validation = forms::validate_profile_draft(
            &st.profile,
            Some(&vm_dir),
            self.runtime.vmm().machine_catalog(),
            self.runtime.vmm().device_catalog(),
        );
        if !validation.can_submit {
            self.emit_error("Invalid Settings", validation.message, effects);
            return;
        }
        let mut updated = st.profile.clone();
        updated.vm.name = updated.vm.name.trim().to_owned();
        if let Ok(mac) = parse_mac_address(&updated.devices.ethernet.mac_address) {
            updated.devices.ethernet.mac_address = format_mac_address(mac);
        }
        let slug = updated.slug.clone();
        let prev = self.library.get(&slug).cloned();
        if let Some(ref prev) = prev {
            // Trace filter is managed directly from the Debug Trace panel, not Settings.
            updated.debug.trace_level = prev.debug.trace_level;
            updated.debug.trace_subsystems = prev.debug.trace_subsystems.clone();
        }
        if self.runtime.is_live(&slug)
            && let Some(prev) = prev
        {
            if prev.devices.ethernet != updated.devices.ethernet
                && let Err(err) = self.runtime.apply_live_ethernet(
                    &slug,
                    &updated.vm.name,
                    &updated.devices.ethernet,
                )
            {
                self.emit_error("Network Update Failed", err, effects);
                return;
            }
            for slot in &updated.hardware.slots {
                let is_optical =
                    slot.device_id == ATAPI_CDROM_ID.0 || slot.device_id == SCSI_CDROM_ID.0;
                let is_floppy = slot.device_id == FLOPPY_DRIVE_ID.0;
                if !is_optical && !is_floppy {
                    continue;
                }
                let prev_raw = prev.storage_image_raw(&slot.slot_id).trim();
                let next_raw = updated.storage_image_raw(&slot.slot_id).trim();
                let prev_ro = prev.storage_read_only(&slot.slot_id, is_optical);
                let next_ro = updated.storage_read_only(&slot.slot_id, is_optical);
                if prev_raw == next_raw && (!is_floppy || prev_ro == next_ro) {
                    continue;
                }
                let res = if next_raw.is_empty() {
                    self.runtime.eject_media(&slug, &slot.slot_id)
                } else if let Some(path) = updated.resolved_slot_image(&slot.slot_id, &vm_dir) {
                    if is_floppy {
                        self.runtime
                            .insert_floppy_image(&slug, &slot.slot_id, &path, next_ro)
                    } else {
                        self.runtime.insert_media_image(&slug, &slot.slot_id, &path)
                    }
                } else {
                    Ok(())
                };
                if let Err(err) = res {
                    self.emit_error("Media Update Failed", err, effects);
                    return;
                }
            }
        }
        match self.library.save_profile(&updated) {
            Ok(()) => {
                self.settings = None;
                self.status_message = format!("Saved settings for '{}'.", updated.vm.name);
                effects.push(Effect::CloseSubWindow(SubWindow::MachineSettings));
            }
            Err(err) => self.emit_error("Save Settings Failed", err, effects),
        }
    }

    fn handle_dialog_result(
        &mut self,
        id: DialogId,
        answer: DialogAnswer,
        effects: &mut Vec<Effect>,
    ) {
        match (id, answer) {
            (DialogId::ConfirmDeleteVm(slug), DialogAnswer::Confirmed(true)) => {
                if self.selected_slug.as_deref() == Some(slug.as_str())
                    && self.capture.is_captured()
                {
                    self.release_capture_into(effects);
                }
                let _ = self.runtime.power_off(&slug, &self.library);
                match self.library.delete_vm(&slug) {
                    Ok(()) => {
                        self.selected_slug = self.library.vms().first().map(|v| v.slug.clone());
                        self.status_message = format!("Deleted virtual machine '{slug}'.");
                    }
                    Err(err) => self.emit_error("Delete Failed", err, effects),
                }
            }
            (DialogId::PickRomWizard, DialogAnswer::Path(Some(path))) => {
                if let Some(parent) = path.parent() {
                    self.library.prefs_mut().recent_rom_dir = Some(parent.display().to_string());
                    let _ = self.library.save_prefs();
                }
                if let Some(ref mut w) = self.wizard {
                    w.profile.firmware.rom_path = path.display().to_string();
                }
            }
            (DialogId::PickRomSettings, DialogAnswer::Path(Some(path))) => {
                if let Some(parent) = path.parent() {
                    self.library.prefs_mut().recent_rom_dir = Some(parent.display().to_string());
                    let _ = self.library.save_prefs();
                }
                if let Some(ref mut st) = self.settings {
                    st.profile.firmware.rom_path = path.display().to_string();
                }
            }
            (DialogId::PickSerialLogSettings, DialogAnswer::Path(Some(path))) => {
                if let Some(ref mut st) = self.settings {
                    st.profile.devices.serial_a.log_path = path.display().to_string();
                }
            }
            (DialogId::PickSwitchTftpRoot, DialogAnswer::Path(Some(path))) => {
                if let Some(ref mut st) = self.app_settings
                    && let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx)
                {
                    sw.tftp_root = path.display().to_string();
                }
            }
            (DialogId::PickSwitchNfsRoot, DialogAnswer::Path(Some(path))) => {
                if let Some(ref mut st) = self.app_settings
                    && let Some(sw) = st.prefs.switches.get_mut(st.selected_switch_idx)
                {
                    sw.nfs_root = path.display().to_string();
                }
            }
            (DialogId::SaveScreenshot(slug), DialogAnswer::Path(Some(path))) => {
                let frame = self
                    .runtime
                    .live(&slug)
                    .and_then(|vm| vm.viewport.as_ref())
                    .and_then(|vp| {
                        vp.with_latest_frame(|fb, _| (fb.width, fb.height, fb.pixels.clone()))
                    });
                match frame {
                    Some((w, h, rgba)) => match encode_rgba_png(&path, w, h, &rgba) {
                        Ok(()) => {
                            self.status_message =
                                format!("Saved screenshot to '{}'.", path.display());
                        }
                        Err(err) => self.emit_error("Screenshot Failed", err, effects),
                    },
                    None => self.emit_error(
                        "Screenshot Failed",
                        "No guest video frame available yet.".to_owned(),
                        effects,
                    ),
                }
            }
            (DialogId::ImportNvram(slug), DialogAnswer::Path(Some(src))) => {
                if let Err(err) = fs::copy(&src, self.library.nvram_path(&slug)) {
                    self.emit_error("Import NVRAM Failed", err.to_string(), effects);
                } else {
                    self.status_message = "Imported NVRAM image.".to_owned();
                }
            }
            (DialogId::ExportNvram(slug), DialogAnswer::Path(Some(dst))) => {
                if let Err(err) = fs::copy(self.library.nvram_path(&slug), &dst) {
                    self.emit_error("Export NVRAM Failed", err.to_string(), effects);
                } else {
                    self.status_message = format!("Exported NVRAM to '{}'.", dst.display());
                }
            }
            (DialogId::ImportPram(slug), DialogAnswer::Path(Some(src))) => {
                if let Err(err) = fs::copy(&src, self.library.pram_path(&slug)) {
                    self.emit_error("Import PRAM Failed", err.to_string(), effects);
                } else {
                    self.status_message = "Imported PRAM image.".to_owned();
                }
            }
            (DialogId::ExportPram(slug), DialogAnswer::Path(Some(dst))) => {
                if let Err(err) = fs::copy(self.library.pram_path(&slug), &dst) {
                    self.emit_error("Export PRAM Failed", err.to_string(), effects);
                } else {
                    self.status_message = format!("Exported PRAM to '{}'.", dst.display());
                }
            }
            (DialogId::ExportTrace(slug), DialogAnswer::Path(Some(dst))) => {
                if let Some(text) = self.runtime.dump_trace(&slug) {
                    match fs::write(&dst, text) {
                        Ok(()) => {
                            self.status_message = format!("Exported trace to '{}'.", dst.display());
                        }
                        Err(err) => {
                            self.emit_error("Export Trace Failed", err.to_string(), effects)
                        }
                    }
                }
            }
            (DialogId::PickStorageImage { slot, kind }, DialogAnswer::Path(Some(path))) => {
                if let Some(slot_id) = self.settings_ide_slot_id(slot) {
                    let slug = self.settings.as_ref().map(|s| s.profile.slug.clone());
                    let read_only = self
                        .settings
                        .as_ref()
                        .is_some_and(|s| s.profile.storage_read_only(&slot_id, false));
                    if kind != SummaryDriveKind::HardDisk
                        && let Some(ref slug) = slug
                        && self.runtime.is_live(slug)
                    {
                        let res = match kind {
                            SummaryDriveKind::Floppy => self
                                .runtime
                                .insert_floppy_image(slug, &slot_id, &path, read_only),
                            SummaryDriveKind::Optical => {
                                self.runtime.insert_media_image(slug, &slot_id, &path)
                            }
                            SummaryDriveKind::HardDisk => Ok(()),
                        };
                        if let Err(err) = res {
                            self.emit_error("Insert Media Failed", err, effects);
                            return;
                        }
                        if let Some(mut saved) = self.library.get(slug).cloned() {
                            saved.set_storage_image(&slot_id, path.display().to_string());
                            let _ = self.library.save_profile(&saved);
                        }
                        self.status_message = format!("Inserted '{}'.", path.display());
                    }
                    if let Some(ref mut st) = self.settings {
                        st.profile
                            .set_storage_image(&slot_id, path.display().to_string());
                    }
                }
            }
            (DialogId::CreateFloppyImage { slot }, DialogAnswer::Path(Some(path))) => {
                if let Some(slot_id) = self.settings_ide_slot_id(slot) {
                    if let Err(err) = create_raw_floppy_image(&path) {
                        self.emit_error("Create Floppy Failed", err.to_string(), effects);
                        return;
                    }
                    let slug = self.settings.as_ref().map(|s| s.profile.slug.clone());
                    if let Some(ref slug) = slug
                        && self.runtime.is_live(slug)
                    {
                        let read_only = self
                            .settings
                            .as_ref()
                            .is_some_and(|s| s.profile.storage_read_only(&slot_id, false));
                        if let Err(err) = self
                            .runtime
                            .insert_floppy_image(slug, &slot_id, &path, read_only)
                        {
                            self.emit_error("Insert Floppy Failed", err, effects);
                            return;
                        }
                        if let Some(mut saved) = self.library.get(slug).cloned() {
                            saved.set_storage_image(&slot_id, path.display().to_string());
                            let _ = self.library.save_profile(&saved);
                        }
                    }
                    if let Some(ref mut st) = self.settings {
                        st.profile
                            .set_storage_image(&slot_id, path.display().to_string());
                    }
                    self.status_message =
                        format!("Created 1.44 MB floppy image '{}'.", path.display());
                }
            }
            (DialogId::PickNewDiskPath, DialogAnswer::Path(Some(path))) => {
                if let Some(ref mut nd) = self.new_disk {
                    nd.path = path.display().to_string();
                }
            }
            (DialogId::PickExpansionParam { slot, param }, DialogAnswer::Path(Some(path))) => {
                self.apply_settings_field(
                    FieldId::ExpansionParam(slot, param),
                    FieldValue::Text(path.display().to_string()),
                );
            }
            (
                DialogId::HotInsertMedia {
                    slug,
                    slot_id,
                    is_floppy,
                },
                DialogAnswer::Path(Some(path)),
            ) => {
                if self.runtime.is_live(&slug) {
                    let res = if is_floppy {
                        let read_only = self
                            .library
                            .get(&slug)
                            .is_some_and(|p| p.storage_read_only(&slot_id, false));
                        self.runtime
                            .insert_floppy_image(&slug, &slot_id, &path, read_only)
                    } else {
                        self.runtime.insert_media_image(&slug, &slot_id, &path)
                    };
                    if let Err(err) = res {
                        self.emit_error("Insert Media Failed", err, effects);
                        return;
                    }
                }
                if let Some(mut profile) = self.library.get(&slug).cloned() {
                    profile.set_storage_image(&slot_id, path.display().to_string());
                    let _ = self.library.save_profile(&profile);
                }
                if let Some(ref mut st) = self.settings
                    && st.profile.slug == slug
                {
                    st.profile
                        .set_storage_image(&slot_id, path.display().to_string());
                }
                let name = path
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or(if is_floppy {
                        "floppy image"
                    } else {
                        "disc image"
                    });
                self.status_message = format!("Inserted '{name}' into {slot_id}.");
            }
            (DialogId::StartSwitchPcap(sw_id), DialogAnswer::Path(Some(path))) => {
                match self.runtime.start_switch_pcap(&sw_id, &path) {
                    Ok(()) => {
                        self.status_message =
                            format!("Capturing traffic on '{sw_id}' to '{}'.", path.display());
                    }
                    Err(err) => self.emit_error("Packet Capture Failed", err, effects),
                }
            }
            _ => {}
        }
    }

    fn selected_is_active_display(&self) -> bool {
        self.selected_slug
            .as_deref()
            .and_then(|s| self.runtime.state_of(s))
            .is_some_and(|st| st != VmState::Stopped)
    }

    fn forward_input_events(&mut self, events: Vec<HostInputEvent>) {
        if let Some(slug) = self.selected_slug.clone() {
            for ev in events {
                self.runtime.send_input(&slug, ev);
            }
        }
    }

    fn release_capture_into(&mut self, effects: &mut Vec<Effect>) {
        let released = self.capture.set_captured(false);
        self.forward_input_events(released);
        effects.push(Effect::SetCapture(false));
    }

    fn toggle_dock_panel(&mut self, panel: DockPanelId, effects: &mut Vec<Effect>) {
        let was_floating = self.library.prefs().dock.is_floating(panel);
        let (is_open, is_floating) = self.library.prefs_mut().dock.toggle_panel(panel);
        let _ = self.library.save_prefs();
        if is_open && is_floating {
            effects.push(Effect::OpenSubWindow(dock_panel_subwindow(panel)));
        } else if !is_open && was_floating {
            effects.push(Effect::CloseSubWindow(dock_panel_subwindow(panel)));
        }
    }

    fn create_new_disk(&mut self, effects: &mut Vec<Effect>) {
        let Some(draft) = self.new_disk.clone() else {
            return;
        };
        let validation = forms::validate_new_disk_draft(&draft);
        if !validation.can_submit {
            self.emit_error("Invalid Disk Image", validation.message, effects);
            return;
        }
        let raw_path = draft.path.trim();
        let target_path = if let Some(ref st) = self.settings {
            resolve_profile_path(raw_path, &self.library.vm_dir(&st.profile.slug))
                .unwrap_or_else(|| PathBuf::from(raw_path))
        } else {
            PathBuf::from(raw_path)
        };
        if let Some(parent) = target_path.parent()
            && !parent.as_os_str().is_empty()
            && let Err(err) = fs::create_dir_all(parent)
        {
            self.emit_error(
                "Create Disk Failed",
                format!("Failed to create directory '{}': {err}", parent.display()),
                effects,
            );
            return;
        }
        let size_bytes = u64::from(draft.size_mib) * 1024 * 1024;
        match create_raw_disk_image(&target_path, size_bytes) {
            Ok(()) => {
                if let Some(slot_id) = self.settings_ide_slot_id(draft.slot)
                    && let Some(ref mut st) = self.settings
                {
                    st.profile
                        .set_storage_image(&slot_id, target_path.display().to_string());
                }
                self.new_disk = None;
                self.status_message = format!(
                    "Created {} MiB disk image '{}'.",
                    draft.size_mib,
                    target_path.display()
                );
                effects.push(Effect::CloseSubWindow(SubWindow::NewDiskDialog));
            }
            Err(err) => self.emit_error("Create Disk Failed", err.to_string(), effects),
        }
    }

    fn settings_storage_slot_info(&self, slot: u8) -> Option<(String, String)> {
        let st = self.settings.as_ref()?;
        let desc = self
            .runtime
            .vmm()
            .machine_catalog()
            .get(&st.profile.hardware.machine_id)?;
        forms::storage_slots(desc)
            .get(usize::from(slot))
            .map(|s| (s.id.to_owned(), s.label.to_owned()))
    }

    fn settings_ide_slot_id(&self, slot: u8) -> Option<String> {
        let st = self.settings.as_ref()?;
        let desc = self
            .runtime
            .vmm()
            .machine_catalog()
            .get(&st.profile.hardware.machine_id)?;
        forms::storage_slots(desc)
            .get(usize::from(slot))
            .map(|s| s.id.to_owned())
    }

    fn pick_settings_storage_image(&self, slot: u8, effects: &mut Vec<Effect>) {
        let Some(slot_id) = self.settings_ide_slot_id(slot) else {
            return;
        };
        let kind = match self
            .settings
            .as_ref()
            .and_then(|st| st.profile.slot_attachment(&slot_id))
            .map(|a| a.device_id.as_str())
        {
            Some(id) if id == FLOPPY_DRIVE_ID.0 => SummaryDriveKind::Floppy,
            Some(id) if id == ATAPI_CDROM_ID.0 || id == SCSI_CDROM_ID.0 => {
                SummaryDriveKind::Optical
            }
            _ => SummaryDriveKind::HardDisk,
        };
        let initial_dir = self
            .settings
            .as_ref()
            .map(|st| self.library.vm_dir(&st.profile.slug));
        match kind {
            SummaryDriveKind::Floppy => {
                effects.push(Effect::PickFile {
                    id: DialogId::PickStorageImage { slot, kind },
                    title: "Select 1.44 MB Floppy Image".to_owned(),
                    initial_dir,
                    filter_name: "Floppy Images",
                    extensions: &["img", "dsk", "flp", "image"],
                });
            }
            SummaryDriveKind::Optical => {
                effects.push(Effect::PickFile {
                    id: DialogId::PickStorageImage { slot, kind },
                    title: "Select Optical Disc Image".to_owned(),
                    initial_dir,
                    filter_name: "Disc Images",
                    extensions: &["iso", "toast", "dmg", "img", "cdr"],
                });
            }
            SummaryDriveKind::HardDisk => {
                effects.push(Effect::PickFile {
                    id: DialogId::PickStorageImage { slot, kind },
                    title: "Select Raw Disk Image".to_owned(),
                    initial_dir,
                    filter_name: "Disk Images",
                    extensions: &["img", "raw", "dsk", "hda"],
                });
            }
        }
    }

    fn open_insert_cd_dialog(&self, slug: String, slot_id: String, effects: &mut Vec<Effect>) {
        let is_floppy = self
            .library
            .get(&slug)
            .and_then(|p| p.slot_attachment(&slot_id))
            .is_some_and(|a| a.device_id == FLOPPY_DRIVE_ID.0);
        if is_floppy {
            effects.push(Effect::PickFile {
                id: DialogId::HotInsertMedia {
                    slug,
                    slot_id,
                    is_floppy: true,
                },
                title: "Insert 1.44 MB Floppy Image".to_owned(),
                initial_dir: None,
                filter_name: "Floppy Images",
                extensions: &["img", "dsk", "flp", "image"],
            });
        } else {
            effects.push(Effect::PickFile {
                id: DialogId::HotInsertMedia {
                    slug,
                    slot_id,
                    is_floppy: false,
                },
                title: "Insert Optical Disc Image".to_owned(),
                initial_dir: None,
                filter_name: "Disc Images",
                extensions: &["iso", "toast", "dmg", "img", "cdr"],
            });
        }
    }

    fn eject_cd_slot(&mut self, slug: &str, slot_id: &str, effects: &mut Vec<Effect>) {
        if self.runtime.is_live(slug)
            && let Err(err) = self.runtime.eject_media(slug, slot_id)
        {
            self.emit_error("Eject Media Failed", err, effects);
            return;
        }
        if let Some(mut profile) = self.library.get(slug).cloned() {
            profile.set_storage_image(slot_id, String::new());
            let _ = self.library.save_profile(&profile);
        }
        self.status_message = format!("Ejected media from {slot_id}.");
    }

    fn format_display_summary(&self, profile: &VmProfile) -> String {
        let Some(desc) = self
            .runtime
            .vmm()
            .machine_catalog()
            .get(&profile.hardware.machine_id)
        else {
            return "Integrated Video".to_owned();
        };
        let Some((slot, dev)) =
            forms::onboard_video_device(desc, self.runtime.vmm().device_catalog())
        else {
            return "Integrated Video".to_owned();
        };
        let vram = profile
            .slot_text_param(slot.id, "vram_mib")
            .or_else(|| forms::enum_param_choices(dev, "vram_mib").map(|(_, default)| default));
        let monitor = profile
            .slot_text_param(slot.id, "monitor")
            .or_else(|| forms::enum_param_choices(dev, "monitor").map(|(_, default)| default));
        let monitor_short = monitor.map(|id| match MonitorPreset::from_id(id) {
            Some(MonitorPreset::DdcMultisync) => "DDC",
            Some(MonitorPreset::AppleMs20) => "MS 20\"",
            Some(MonitorPreset::AppleMs17) => "MS 17\"",
            Some(MonitorPreset::Apple13Rgb) => "13\" RGB",
            Some(MonitorPreset::VgaMultisync) => "VGA",
            Some(MonitorPreset::None) => "Headless",
            None => id,
        });
        match (vram, monitor_short) {
            (Some(v), Some(m)) => format!("{} · {v} MiB · {m}", dev.name),
            (Some(v), None) => format!("{} · {v} MiB", dev.name),
            (None, Some(m)) => format!("{} · {m}", dev.name),
            (None, None) => dev.name.to_owned(),
        }
    }

    fn format_network_summary(&self, profile: &VmProfile) -> String {
        let Some(ref sw_id) = profile.devices.ethernet.switch_id else {
            return "Not connected".to_owned();
        };
        let label = self
            .library
            .prefs()
            .switches
            .iter()
            .find(|s| &s.id == sw_id)
            .map_or(sw_id.as_str(), |s| s.name.as_str());
        if profile.devices.ethernet.connected {
            label.to_owned()
        } else {
            format!("{label} (unplugged)")
        }
    }

    fn emit_error(&mut self, title: &str, body: String, effects: &mut Vec<Effect>) {
        self.status_message = body.clone();
        effects.push(Effect::Alert {
            title: title.to_owned(),
            body,
            is_error: true,
        });
    }
}

fn build_summary_drives(profile: &VmProfile, vm_dir: &Path) -> Vec<SummaryDrive> {
    profile
        .hardware
        .slots
        .iter()
        .filter_map(|slot| {
            let kind = if slot.device_id == FLOPPY_DRIVE_ID.0 {
                SummaryDriveKind::Floppy
            } else if slot.device_id == ATAPI_CDROM_ID.0 || slot.device_id == SCSI_CDROM_ID.0 {
                SummaryDriveKind::Optical
            } else if slot.device_id == ATA_DISK_ID.0 || slot.device_id == SCSI_DISK_ID.0 {
                SummaryDriveKind::HardDisk
            } else {
                return None;
            };
            let slot_label = match slot.slot_id.as_str() {
                "floppy-0" => "Floppy 0",
                "ide0-master" => "IDE0 Master",
                "ide0-slave" => "IDE0 Slave",
                "ide1-master" => "IDE1 Master",
                "ide1-slave" => "IDE1 Slave",
                "scsi-0" => "SCSI ID 0",
                "scsi-1" => "SCSI ID 1",
                "scsi-2" => "SCSI ID 2",
                "scsi-3" => "SCSI ID 3",
                "scsi-4" => "SCSI ID 4",
                "scsi-5" => "SCSI ID 5",
                "scsi-6" => "SCSI ID 6",
                other => other,
            }
            .to_owned();
            let raw = profile.storage_image_raw(&slot.slot_id).trim();
            if raw.is_empty() {
                Some(SummaryDrive {
                    slot_id: slot.slot_id.clone(),
                    slot_label,
                    kind,
                    media_name: match kind {
                        SummaryDriveKind::Floppy => "No disk".to_owned(),
                        SummaryDriveKind::Optical => "Empty tray".to_owned(),
                        SummaryDriveKind::HardDisk => "Unassigned".to_owned(),
                    },
                    detail: None,
                    tone: StatusTone::Neutral,
                    has_media: false,
                })
            } else {
                let media_name = Path::new(raw)
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or(raw)
                    .to_owned();
                let resolved = profile.resolved_slot_image(&slot.slot_id, vm_dir);
                let (detail, tone) = match resolved.and_then(|p| fs::metadata(p).ok()) {
                    Some(m) if m.is_file() => (Some(format_bytes(m.len())), StatusTone::Ok),
                    _ => (Some("Missing".to_owned()), StatusTone::Error),
                };
                Some(SummaryDrive {
                    slot_id: slot.slot_id.clone(),
                    slot_label,
                    kind,
                    media_name,
                    detail,
                    tone,
                    has_media: true,
                })
            }
        })
        .collect()
}

const fn dock_panel_subwindow(panel: DockPanelId) -> SubWindow {
    match panel {
        DockPanelId::SerialConsole => SubWindow::SerialConsole,
        DockPanelId::DebugTrace => SubWindow::DebugTrace,
    }
}

fn file_summary(path: &Path) -> String {
    match fs::metadata(path) {
        Ok(m) => format!("Managed ({})", format_bytes(m.len())),
        Err(_) => "Managed (clean)".to_owned(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct NoopWake;
    impl WakeSink for NoopWake {
        fn wake(&self) {}
    }

    fn temp_root(tag: &str) -> PathBuf {
        let p = std::env::temp_dir().join(format!(
            "rustyppc-ctrl-{tag}-{}-{}",
            std::process::id(),
            now_unix_secs()
        ));
        let _ = fs::remove_dir_all(&p);
        p
    }

    #[test]
    fn controller_wizard_settings_clone_delete_and_command_enablement_flow() {
        let root = temp_root("flow");
        let mut ctrl = AppController::new(root.clone(), Arc::new(NoopWake)).expect("init ctrl");

        // Empty library starts on Welcome view with PowerOn disabled.
        assert!(matches!(ctrl.right_pane(), RightPaneView::Welcome));
        assert!(!ctrl.command_state(CommandId::PowerOn).enabled.is_enabled());
        assert_eq!(ctrl.theme_mode(), ThemeMode::System);

        // Open New Machine wizard and create a Gossamer VM.
        let eff = ctrl.apply(AppAction::Command(CommandId::NewMachine));
        assert!(eff.contains(&Effect::OpenSubWindow(SubWindow::NewMachineWizard)));
        assert_eq!(ctrl.wizard_step(), Some(WizardStep::Machine));

        let _ = ctrl.apply(AppAction::WizardNext);
        assert_eq!(ctrl.wizard_step(), Some(WizardStep::Hardware));
        let _ = ctrl.apply(AppAction::WizardFieldChanged(
            FieldId::DimmSlots,
            FieldValue::DimmSlot { slot: 0, mib: 128 },
        ));
        let _ = ctrl.apply(AppAction::WizardFieldChanged(
            FieldId::DimmSlots,
            FieldValue::DimmSlot { slot: 1, mib: 128 },
        ));
        let _ = ctrl.apply(AppAction::WizardNext);
        let _ = ctrl.apply(AppAction::WizardNext);
        let _ = ctrl.apply(AppAction::WizardFieldChanged(
            FieldId::VmName,
            FieldValue::Text("G3 Test Box".to_owned()),
        ));
        let eff = ctrl.apply(AppAction::WizardFinish);
        assert!(eff.contains(&Effect::CloseSubWindow(SubWindow::NewMachineWizard)));
        assert_eq!(ctrl.selected_slug(), Some("g3-test-box"));

        // Stopped VM renders VMware-style Summary view with 256 MiB dual-DIMM RAM.
        match ctrl.right_pane() {
            RightPaneView::Summary(sum) => {
                assert_eq!(sum.name, "G3 Test Box");
                assert_eq!(sum.ram_mib, 256);
                assert_eq!(sum.dimm_mib, vec![128, 128, 0]);
                assert_eq!(sum.display_summary, "ATI 3D RAGE PRO · 6 MiB · DDC");
            }
            other => panic!("expected Summary view, got {other:?}"),
        }
        assert!(ctrl.command_state(CommandId::PowerOn).enabled.is_enabled());
        assert!(
            ctrl.command_state(CommandId::BootToOpenFirmware)
                .enabled
                .is_enabled()
        );
        assert!(!ctrl.command_state(CommandId::Pause).enabled.is_enabled());

        // Default Gossamer VM starts with ide0-master (HDD) and ide1-master (empty CD-ROM).
        let prof = ctrl.selected_profile().unwrap();
        assert_eq!(
            prof.slot_attachment("ide0-master")
                .map(|s| s.device_id.as_str()),
            Some(ATA_DISK_ID.0)
        );
        assert_eq!(prof.first_cdrom_slot(), Some("ide1-master"));
        assert!(
            ctrl.command_state(CommandId::InsertCdImage)
                .enabled
                .is_enabled()
        );
        assert!(!ctrl.command_state(CommandId::EjectCd).enabled.is_enabled());

        // Global App Settings works with or without a selected VM and persists theme/display prefs.
        assert!(
            ctrl.command_state(CommandId::OpenAppSettings)
                .enabled
                .is_enabled()
        );
        assert!(
            ctrl.command_state(CommandId::OpenLibraryFolder)
                .enabled
                .is_enabled()
        );
        assert!(
            ctrl.command_state(CommandId::ScaleDouble)
                .enabled
                .is_enabled()
        );
        let eff = ctrl.apply(AppAction::Command(CommandId::OpenAppSettings));
        assert!(eff.contains(&Effect::OpenSubWindow(SubWindow::AppSettings)));
        assert_eq!(ctrl.app_settings_sections().len(), 2);
        let _ = ctrl.apply(AppAction::AppSettingsFieldChanged(
            FieldId::AppTheme,
            FieldValue::Index(2), // Dark
        ));
        let _ = ctrl.apply(AppAction::AppSettingsSelectCategory(
            AppSettingsCategory::Display,
        ));
        let _ = ctrl.apply(AppAction::AppSettingsFieldChanged(
            FieldId::ScaleMode,
            FieldValue::Index(2), // Double
        ));
        let _ = ctrl.apply(AppAction::AppSettingsFieldChanged(
            FieldId::FilterMode,
            FieldValue::Index(1), // Nearest
        ));
        let eff = ctrl.apply(AppAction::AppSettingsSave);
        assert!(eff.contains(&Effect::ThemeChanged(ThemeMode::Dark)));
        assert!(eff.contains(&Effect::CloseSubWindow(SubWindow::AppSettings)));
        assert_eq!(ctrl.theme_mode(), ThemeMode::Dark);
        assert!(ctrl.command_state(CommandId::ScaleDouble).checked);
        assert!(ctrl.command_state(CommandId::FilterNearest).checked);

        // Global App Settings -> Virtual Switches creates, validates, and persists custom switch.
        let _ = ctrl.apply(AppAction::Command(CommandId::OpenAppSettings));
        let _ = ctrl.apply(AppAction::AppSettingsSelectCategory(
            AppSettingsCategory::VirtualSwitches,
        ));
        assert!(ctrl.app_settings_validation().unwrap().can_submit);
        let _ = ctrl.apply(AppAction::AppSettingsFieldAction(
            FieldActionId::AddVirtualSwitch,
        ));
        let _ = ctrl.apply(AppAction::AppSettingsFieldChanged(
            FieldId::AppSwitchName,
            FieldValue::Text("Lab LAN".to_owned()),
        ));
        let _ = ctrl.apply(AppAction::AppSettingsSave);
        assert_eq!(ctrl.library.prefs().switches.len(), 3);
        assert_eq!(ctrl.library.prefs().switches[2].name, "Lab LAN");
        assert!(
            ctrl.runtime
                .switch_info(&ctrl.library.prefs().switches[2].id)
                .is_some()
        );

        // VM Settings -> Network binds to custom switch, toggles link, and regenerates MAC.
        let _ = ctrl.apply(AppAction::Command(CommandId::OpenVmSettings));
        let _ = ctrl.apply(AppAction::SettingsSelectCategory(SettingsCategory::Network));
        let orig_mac = ctrl
            .selected_profile()
            .unwrap()
            .devices
            .ethernet
            .mac_address
            .clone();
        let _ = ctrl.apply(AppAction::SettingsFieldChanged(
            FieldId::EthSwitch,
            FieldValue::Index(3), // 0 = Not Connected, 1..=3 = switches
        ));
        let _ = ctrl.apply(AppAction::SettingsFieldChanged(
            FieldId::EthConnected,
            FieldValue::Bool(false),
        ));
        let _ = ctrl.apply(AppAction::SettingsFieldAction(
            FieldActionId::GenerateMacAddress,
        ));
        let _ = ctrl.apply(AppAction::SettingsSave);
        let updated_eth = &ctrl.selected_profile().unwrap().devices.ethernet;
        assert_eq!(
            updated_eth.switch_id.as_deref(),
            Some(ctrl.library.prefs().switches[2].id.as_str())
        );
        assert!(!updated_eth.connected);
        assert_ne!(updated_eth.mac_address, orig_mac);
        match ctrl.right_pane() {
            RightPaneView::Summary(sum) => {
                assert_eq!(sum.network_summary, "Lab LAN (unplugged)");
                assert_eq!(sum.mac_address, updated_eth.mac_address);
            }
            other => panic!("expected Summary view, got {other:?}"),
        }

        // Settings editor updates Display (VRAM & Monitor), Storage (create sparse disk), and Debug.fast_idle.
        let _ = ctrl.apply(AppAction::Command(CommandId::OpenVmSettings));
        let _ = ctrl.apply(AppAction::SettingsSelectCategory(SettingsCategory::Display));
        assert_eq!(ctrl.settings_sections().len(), 1);
        let _ = ctrl.apply(AppAction::SettingsFieldChanged(
            FieldId::OnboardVideoVram,
            FieldValue::Index(1), // 4 MiB
        ));
        let _ = ctrl.apply(AppAction::SettingsFieldChanged(
            FieldId::OnboardVideoMonitor,
            FieldValue::Index(2), // Apple Multiple Scan 17"
        ));
        let _ = ctrl.apply(AppAction::SettingsSelectCategory(SettingsCategory::Storage));
        assert_eq!(ctrl.settings_sections().len(), 12);
        // Create a blank 1.44 MB floppy image on slot index 0 (floppy-0).
        let new_floppy = root.join("test-floppy.img");
        let eff = ctrl.apply(AppAction::SettingsFieldAction(
            FieldActionId::NewFloppyImage(0),
        ));
        let floppy_save = eff
            .into_iter()
            .find_map(|e| match e {
                Effect::SaveFile { id, .. } => Some(id),
                _ => None,
            })
            .expect("NewFloppyImage must open SaveFile dialog");
        let _ = ctrl.apply(AppAction::DialogResult(
            floppy_save,
            DialogAnswer::Path(Some(new_floppy.clone())),
        ));
        assert_eq!(
            fs::metadata(&new_floppy).unwrap().len(),
            rustyppc_devices::storage::swim3::FLOPPY_HD_SIZE_BYTES
        );
        // Eject the floppy image before saving so the removable-drives test below starts empty.
        let _ = ctrl.apply(AppAction::SettingsFieldAction(
            FieldActionId::EjectDiscImage(0),
        ));
        let new_disk = root.join("test-hdd.img");
        let eff = ctrl.apply(AppAction::SettingsFieldAction(FieldActionId::NewDiskImage(
            1,
        )));
        assert!(eff.contains(&Effect::OpenSubWindow(SubWindow::NewDiskDialog)));
        let _ = ctrl.apply(AppAction::NewDiskFieldChanged(
            FieldId::NewDiskPath,
            FieldValue::Text(new_disk.display().to_string()),
        ));
        let _ = ctrl.apply(AppAction::NewDiskFieldChanged(
            FieldId::NewDiskSizeMib,
            FieldValue::Uint(1),
        ));
        let eff = ctrl.apply(AppAction::NewDiskCreate);
        assert!(eff.contains(&Effect::CloseSubWindow(SubWindow::NewDiskDialog)));
        assert!(new_disk.is_file());
        // Attach a SCSI-2 disk on slot index 5 (scsi-0) via New Disk dialog.
        let _ = ctrl.apply(AppAction::SettingsFieldChanged(
            FieldId::StorageDevice(5),
            FieldValue::Index(1),
        ));
        let scsi_disk = root.join("test-scsi0.img");
        let _ = ctrl.apply(AppAction::SettingsFieldAction(FieldActionId::NewDiskImage(
            5,
        )));
        let _ = ctrl.apply(AppAction::NewDiskFieldChanged(
            FieldId::NewDiskPath,
            FieldValue::Text(scsi_disk.display().to_string()),
        ));
        let _ = ctrl.apply(AppAction::NewDiskFieldChanged(
            FieldId::NewDiskSizeMib,
            FieldValue::Uint(1),
        ));
        let _ = ctrl.apply(AppAction::NewDiskCreate);
        assert!(scsi_disk.is_file());
        let _ = ctrl.apply(AppAction::SettingsSelectCategory(SettingsCategory::System));
        // Select 300 MHz (index 2 in 233/266/300/333 MHz).
        let _ = ctrl.apply(AppAction::SettingsFieldChanged(
            FieldId::CpuClockMhz,
            FieldValue::Index(2),
        ));
        let _ = ctrl.apply(AppAction::SettingsSelectCategory(
            SettingsCategory::ExpansionSlots,
        ));
        // Expansion slots list personality-0 plus PCI slots A/B/C (4 sections).
        assert_eq!(ctrl.settings_sections().len(), 4);
        // Clear personality-0 (index 0 = Empty) then re-attach Whisper Audio I/O (index 1).
        let _ = ctrl.apply(AppAction::SettingsFieldChanged(
            FieldId::ExpansionDevice(0),
            FieldValue::Index(0),
        ));
        let _ = ctrl.apply(AppAction::SettingsFieldChanged(
            FieldId::ExpansionDevice(0),
            FieldValue::Index(1),
        ));
        let _ = ctrl.apply(AppAction::SettingsSelectCategory(SettingsCategory::Debug));
        let _ = ctrl.apply(AppAction::SettingsFieldChanged(
            FieldId::FastIdle,
            FieldValue::Bool(true),
        ));
        let eff = ctrl.apply(AppAction::SettingsSave);
        assert!(eff.contains(&Effect::CloseSubWindow(SubWindow::MachineSettings)));
        assert_eq!(
            ctrl.selected_profile().unwrap().hardware.cpu_clock_mhz,
            Some(300)
        );
        assert_eq!(
            ctrl.selected_profile()
                .unwrap()
                .slot_attachment("personality-0")
                .map(|a| a.device_id.as_str()),
            Some("personality.whisper-audio")
        );
        assert_eq!(
            ctrl.selected_profile()
                .unwrap()
                .slot_text_param("onboard-video", "vram_mib"),
            Some("4")
        );
        assert_eq!(
            ctrl.selected_profile()
                .unwrap()
                .slot_text_param("onboard-video", "monitor"),
            Some("apple-ms17")
        );
        assert_eq!(
            ctrl.selected_profile().unwrap().storage_image_raw("scsi-0"),
            scsi_disk.display().to_string()
        );
        let status_leds = ctrl.status_bar().leds;
        let led_labels: Vec<&str> = status_leds.iter().map(|l| l.label).collect();
        assert_eq!(led_labels, vec!["HDD", "CD", "FDD", "NET", "GDB"]);
        let led_clicks: Vec<Option<CommandId>> = status_leds.iter().map(|l| l.on_click).collect();
        assert_eq!(
            led_clicks,
            vec![
                None,
                Some(CommandId::InsertCdImage),
                Some(CommandId::InsertFloppyImage),
                Some(CommandId::OpenVmSettings),
                Some(CommandId::ToggleGdbServer),
            ]
        );
        match ctrl.right_pane() {
            RightPaneView::Summary(sum) => {
                assert_eq!(sum.cpu_model, "MPC750 · 300 MHz");
                assert_eq!(sum.display_summary, "ATI 3D RAGE PRO · 4 MiB · MS 17\"");
                assert_eq!(sum.drives.len(), 4);
                assert!(sum.drives.iter().any(|d| d.slot_label == "Floppy 0"));
                assert!(sum.drives.iter().any(|d| d.slot_label == "SCSI ID 0"));
            }
            other => panic!("expected Summary view, got {other:?}"),
        }
        assert_eq!(
            ctrl.selected_profile()
                .unwrap()
                .storage_image_raw("ide0-master"),
            new_disk.display().to_string()
        );

        // Per-VM Debug Trace filter persists in machine.toml and survives Settings saves.
        let custom_filter = rustyppc_debug::trace::TraceFilter::new(
            rustyppc_debug::trace::TraceSubsystem::STORAGE
                | rustyppc_debug::trace::TraceSubsystem::DBDMA,
            rustyppc_debug::trace::TraceLevel::Debug,
        );
        let _ = ctrl.apply(AppAction::TraceSetFilter(custom_filter));
        assert_eq!(ctrl.selected_trace_filter(), custom_filter);
        assert_eq!(
            ctrl.selected_profile().unwrap().debug.trace_filter(),
            custom_filter
        );
        let _ = ctrl.apply(AppAction::Command(CommandId::OpenVmSettings));
        let _ = ctrl.apply(AppAction::SettingsSave);
        assert_eq!(
            ctrl.selected_profile().unwrap().debug.trace_filter(),
            custom_filter
        );

        // Insert & eject optical disc via Machine menu commands updates persisted profile.
        let iso_path = root.join("test.iso");
        fs::write(&iso_path, vec![0u8; 4096]).unwrap();
        let eff = ctrl.apply(AppAction::Command(CommandId::InsertCdImage));
        let pick_id = eff
            .into_iter()
            .find_map(|e| match e {
                Effect::PickFile { id, .. } => Some(id),
                _ => None,
            })
            .expect("InsertCdImage must open PickFile dialog");
        let _ = ctrl.apply(AppAction::DialogResult(
            pick_id,
            DialogAnswer::Path(Some(iso_path.clone())),
        ));
        assert!(ctrl.command_state(CommandId::EjectCd).enabled.is_enabled());
        let _ = ctrl.apply(AppAction::Command(CommandId::EjectCd));
        assert!(!ctrl.command_state(CommandId::EjectCd).enabled.is_enabled());

        // Dynamic per-drive removable list exposes each optical slot and targets them individually.
        {
            let mut prof = ctrl.selected_profile().unwrap().clone();
            prof.hardware
                .slots
                .push(crate::core::store::StoredSlotAttachment {
                    slot_id: "scsi-3".to_owned(),
                    device_id: SCSI_CDROM_ID.0.to_owned(),
                    params: std::collections::BTreeMap::new(),
                });
            ctrl.library.save_profile(&prof).unwrap();
        }
        let drives = ctrl.selected_removable_drives();
        assert_eq!(drives.len(), 3);
        assert_eq!(drives[0].slot_id, "floppy-0");
        assert_eq!(drives[1].slot_id, "ide1-master");
        assert_eq!(drives[2].slot_id, "scsi-3");
        assert!(drives[0].media_name.is_none());
        assert!(drives[1].media_name.is_none());
        assert!(drives[2].media_name.is_none());

        let flp_path = root.join("boot.img");
        create_raw_floppy_image(&flp_path).unwrap();
        let eff = ctrl.apply(AppAction::InsertMediaSlot("floppy-0".to_owned()));
        let flp_pick = eff
            .into_iter()
            .find_map(|e| match e {
                Effect::PickFile { id, .. } => Some(id),
                _ => None,
            })
            .expect("InsertMediaSlot(floppy-0) must open PickFile dialog");
        let _ = ctrl.apply(AppAction::DialogResult(
            flp_pick,
            DialogAnswer::Path(Some(flp_path.clone())),
        ));
        assert_eq!(
            ctrl.selected_removable_drives()[0].media_name.as_deref(),
            Some("boot.img")
        );
        let _ = ctrl.apply(AppAction::EjectMediaSlot("floppy-0".to_owned()));
        assert!(ctrl.selected_removable_drives()[0].media_name.is_none());

        let eff = ctrl.apply(AppAction::InsertMediaSlot("scsi-3".to_owned()));
        let scsi_pick = eff
            .into_iter()
            .find_map(|e| match e {
                Effect::PickFile { id, .. } => Some(id),
                _ => None,
            })
            .expect("InsertMediaSlot must open PickFile dialog");
        let _ = ctrl.apply(AppAction::DialogResult(
            scsi_pick,
            DialogAnswer::Path(Some(iso_path.clone())),
        ));
        let drives = ctrl.selected_removable_drives();
        assert!(drives[1].media_name.is_none());
        assert_eq!(drives[2].media_name.as_deref(), Some("test.iso"));
        let _ = ctrl.apply(AppAction::EjectMediaSlot("scsi-3".to_owned()));
        assert!(ctrl.selected_removable_drives()[2].media_name.is_none());

        // Clone VM creates a second independent entry.
        let _ = ctrl.apply(AppAction::Command(CommandId::DuplicateMachine));
        assert_eq!(ctrl.sidebar_rows().len(), 2);

        // Delete requests explicit Confirm effect first; confirming removes it.
        let eff = ctrl.apply(AppAction::Command(CommandId::DeleteMachine));
        let confirm_id = eff
            .into_iter()
            .find_map(|e| match e {
                Effect::Confirm { id, .. } => Some(id),
                _ => None,
            })
            .expect("delete must ask for confirmation");
        let _ = ctrl.apply(AppAction::DialogResult(
            confirm_id,
            DialogAnswer::Confirmed(true),
        ));
        assert_eq!(ctrl.sidebar_rows().len(), 1);

        ctrl.shutdown();
        let _ = fs::remove_dir_all(&root);
    }
}
