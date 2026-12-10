//! Native Win32 menu bar, dynamic `WM_INITMENUPOPUP` sync, popup context menus, and dark menu bar painting.

use rustyppc_ui::core::controller::{AppController, CommandId};
use windows::Win32::Foundation::{HWND, LPARAM, LRESULT, POINT, RECT, WPARAM};
use windows::Win32::Graphics::Gdi::{
    CreateSolidBrush, DT_CENTER, DT_HIDEPREFIX, DT_SINGLELINE, DT_VCENTER, DeleteObject, DrawTextW,
    FillRect, GetWindowDC, HDC, ReleaseDC, SetBkMode, SetTextColor, TRANSPARENT,
};
use windows::Win32::UI::Controls::{ODS_HOTLIGHT, ODS_INACTIVE, ODS_NOACCEL, ODS_SELECTED};
use windows::Win32::UI::WindowsAndMessaging::{
    AppendMenuW, CheckMenuItem, CreateMenu, CreatePopupMenu, EnableMenuItem, GetMenuBarInfo,
    GetMenuItemCount, GetMenuItemID, GetMenuStringW, GetWindowRect, HMENU, MENUBARINFO,
    MF_BYCOMMAND, MF_BYPOSITION, MF_CHECKED, MF_DISABLED, MF_ENABLED, MF_GRAYED, MF_POPUP,
    MF_SEPARATOR, MF_STRING, MF_UNCHECKED, OBJID_MENU, TPM_LEFTALIGN, TPM_RETURNCMD, TPM_TOPALIGN,
    TrackPopupMenu,
};
use windows::core::PCWSTR;

use crate::shell::win32::theme::WinPalette;

/// Undocumented Win32 message sent to draw the menu bar background under visual styles.
pub const WM_UAHDRAWMENU: u32 = 0x0091;
/// Undocumented Win32 message sent to draw one top-level menu bar item under visual styles.
pub const WM_UAHDRAWMENUITEM: u32 = 0x0092;

#[repr(C)]
struct UahMenu {
    hmenu: HMENU,
    hdc: HDC,
    flags: u32,
}

#[repr(C)]
struct UahMenuItemMetrics {
    rgsize_bar: [u32; 4],
    rgsize_popup: [u32; 8],
}

#[repr(C)]
struct UahMenuPopupMetrics {
    rgcx: [u32; 4],
    f_update_max_widths: u32,
}

#[repr(C)]
struct UahDrawMenuItem {
    dis_ctl_type: u32,
    dis_ctl_id: u32,
    dis_item_id: u32,
    dis_item_action: u32,
    dis_item_state: u32,
    dis_hwnd_item: HWND,
    dis_hdc: HDC,
    dis_rc_item: RECT,
    dis_item_data: usize,
    um: UahMenu,
    umi_position: i32,
    umi_metrics: UahMenuItemMetrics,
    umi_popup_metrics: UahMenuPopupMetrics,
}

/// Converts a [`CommandId`] to a non-zero Win32 `WM_COMMAND` menu identifier.
pub const fn cmd_to_id(cmd: CommandId) -> usize {
    match cmd {
        CommandId::NewMachine => 1001,
        CommandId::OpenLibraryFolder => 1002,
        CommandId::OpenAppSettings => 1003,
        CommandId::Quit => 1006,

        CommandId::PowerOn => 2001,
        CommandId::BootToOpenFirmware => 2002,
        CommandId::Pause => 2003,
        CommandId::Resume => 2004,
        CommandId::SoftReset => 2005,
        CommandId::HardReset => 2006,
        CommandId::ResetToOpenFirmware => 2007,
        CommandId::PowerOff => 2008,
        CommandId::TapCmdOptOF => 2009,
        CommandId::TapCmdOptPR => 2010,
        CommandId::TapPowerKey => 2011,
        CommandId::SaveSnapshot => 2012,
        CommandId::OpenSnapshots => 2013,
        CommandId::Screenshot => 2014,
        CommandId::InsertCdImage => 2015,
        CommandId::EjectCd => 2016,
        CommandId::OpenVmSettings => 2017,
        CommandId::DuplicateMachine => 2018,
        CommandId::RevealMachineFolder => 2019,
        CommandId::DeleteMachine => 2020,

        CommandId::ScaleFit => 3001,
        CommandId::ScaleActual => 3002,
        CommandId::ScaleDouble => 3003,
        CommandId::ScaleStretch => 3004,
        CommandId::FilterLinear => 3005,
        CommandId::FilterNearest => 3006,
        CommandId::ToggleFullscreen => 3007,
        CommandId::SizeWindowToDisplay => 3008,
        CommandId::ThemeSystem => 3009,
        CommandId::ThemeLight => 3010,
        CommandId::ThemeDark => 3011,

        CommandId::OpenSerialConsole => 4001,
        CommandId::ToggleGdbServer => 4002,
        CommandId::OpenDebugTrace => 4003,

        CommandId::About => 5001,
    }
}

/// Maps a Win32 menu command identifier back to [`CommandId`].
pub const fn id_to_cmd(id: u32) -> Option<CommandId> {
    match id {
        1001 => Some(CommandId::NewMachine),
        1002 => Some(CommandId::OpenLibraryFolder),
        1003 => Some(CommandId::OpenAppSettings),
        1006 => Some(CommandId::Quit),

        2001 => Some(CommandId::PowerOn),
        2002 => Some(CommandId::BootToOpenFirmware),
        2003 => Some(CommandId::Pause),
        2004 => Some(CommandId::Resume),
        2005 => Some(CommandId::SoftReset),
        2006 => Some(CommandId::HardReset),
        2007 => Some(CommandId::ResetToOpenFirmware),
        2008 => Some(CommandId::PowerOff),
        2009 => Some(CommandId::TapCmdOptOF),
        2010 => Some(CommandId::TapCmdOptPR),
        2011 => Some(CommandId::TapPowerKey),
        2012 => Some(CommandId::SaveSnapshot),
        2013 => Some(CommandId::OpenSnapshots),
        2014 => Some(CommandId::Screenshot),
        2015 => Some(CommandId::InsertCdImage),
        2016 => Some(CommandId::EjectCd),
        2017 => Some(CommandId::OpenVmSettings),
        2018 => Some(CommandId::DuplicateMachine),
        2019 => Some(CommandId::RevealMachineFolder),
        2020 => Some(CommandId::DeleteMachine),

        3001 => Some(CommandId::ScaleFit),
        3002 => Some(CommandId::ScaleActual),
        3003 => Some(CommandId::ScaleDouble),
        3004 => Some(CommandId::ScaleStretch),
        3005 => Some(CommandId::FilterLinear),
        3006 => Some(CommandId::FilterNearest),
        3007 => Some(CommandId::ToggleFullscreen),
        3008 => Some(CommandId::SizeWindowToDisplay),
        3009 => Some(CommandId::ThemeSystem),
        3010 => Some(CommandId::ThemeLight),
        3011 => Some(CommandId::ThemeDark),

        4001 => Some(CommandId::OpenSerialConsole),
        4002 => Some(CommandId::ToggleGdbServer),
        4003 => Some(CommandId::OpenDebugTrace),

        5001 => Some(CommandId::About),
        _ => None,
    }
}

/// Human-readable label for dropdown/context menus.
pub const fn command_label(cmd: CommandId) -> &'static str {
    match cmd {
        CommandId::NewMachine => "New Virtual Machine...\tCtrl+N",
        CommandId::OpenLibraryFolder => "Open Library Folder",
        CommandId::OpenAppSettings => "Settings...\tCtrl+,",
        CommandId::Quit => "Exit\tAlt+F4",
        CommandId::DuplicateMachine => "Clone Virtual Machine",
        CommandId::DeleteMachine => "Delete Virtual Machine...",
        CommandId::OpenVmSettings => "VM Settings...\tCtrl+D",
        CommandId::RevealMachineFolder => "Open VM Folder",
        CommandId::PowerOn => "Power On",
        CommandId::BootToOpenFirmware => "Boot to Open Firmware (Cmd+Opt+O+F)",
        CommandId::Pause => "Pause",
        CommandId::Resume => "Resume",
        CommandId::SoftReset => "Soft Reset",
        CommandId::HardReset => "Hard Reset",
        CommandId::ResetToOpenFirmware => "Reset to Open Firmware",
        CommandId::PowerOff => "Hard Power Off",
        CommandId::TapCmdOptOF => "Tap Cmd+Opt+O+F (Open Firmware)",
        CommandId::TapCmdOptPR => "Tap Cmd+Opt+P+R (Zap PRAM)",
        CommandId::TapPowerKey => "Soft Power Off (Power Key)",
        CommandId::SaveSnapshot => "Save Snapshot",
        CommandId::OpenSnapshots => "Snapshot Manager...",
        CommandId::Screenshot => "Save Screenshot...",
        CommandId::InsertCdImage => "Insert Disc Image...",
        CommandId::EjectCd => "Eject Disc",
        CommandId::ScaleFit => "Fit to Window",
        CommandId::ScaleActual => "Actual Size (1x)",
        CommandId::ScaleDouble => "Double Size (2x)",
        CommandId::ScaleStretch => "Stretch",
        CommandId::FilterLinear => "Smooth (Linear)",
        CommandId::FilterNearest => "Sharp (Nearest)",
        CommandId::ToggleFullscreen => "Full Screen\tF11",
        CommandId::SizeWindowToDisplay => "Size Window to Display",
        CommandId::ThemeSystem => "Follow System",
        CommandId::ThemeLight => "Light",
        CommandId::ThemeDark => "Dark",
        CommandId::OpenSerialConsole => "Serial Console...",
        CommandId::ToggleGdbServer => "GDB Remote Server",
        CommandId::OpenDebugTrace => "Debug Trace...",
        CommandId::About => "About RustyPPC",
    }
}

/// Builds the main window's native Win32 menu bar (`File / Machine / View / Tools / Help`).
pub fn build_main_menu() -> windows::core::Result<HMENU> {
    // SAFETY: Standard Win32 menu construction using null-terminated UTF-16 strings.
    unsafe {
        let bar = CreateMenu()?;

        let file = CreatePopupMenu()?;
        add_cmd(
            file,
            CommandId::NewMachine,
            "&New Virtual Machine...\tCtrl+N",
        );
        add_cmd(file, CommandId::OpenLibraryFolder, "Open &Library Folder");
        add_sep(file);
        add_cmd(file, CommandId::OpenAppSettings, "&Settings...\tCtrl+,");
        add_sep(file);
        add_cmd(file, CommandId::Quit, "E&xit\tAlt+F4");
        add_submenu(bar, file, "&File");

        let machine = CreatePopupMenu()?;
        add_cmd(machine, CommandId::PowerOn, "Power &On");
        add_cmd(
            machine,
            CommandId::BootToOpenFirmware,
            "Boot to &Open Firmware",
        );
        add_cmd(machine, CommandId::Pause, "&Pause");
        add_cmd(machine, CommandId::Resume, "&Resume");
        add_sep(machine);
        add_cmd(machine, CommandId::SoftReset, "Soft &Reset");
        add_cmd(machine, CommandId::HardReset, "&Hard Reset");
        add_cmd(
            machine,
            CommandId::ResetToOpenFirmware,
            "Reset to Open &Firmware",
        );
        add_cmd(machine, CommandId::TapPowerKey, "Soft Power O&ff");
        add_cmd(machine, CommandId::PowerOff, "&Hard Power Off");
        add_sep(machine);

        let keys = CreatePopupMenu()?;
        add_cmd(
            keys,
            CommandId::TapCmdOptOF,
            "Tap Cmd+Opt+O+F (Open Firmware)",
        );
        add_cmd(keys, CommandId::TapCmdOptPR, "Tap Cmd+Opt+P+R (Zap PRAM)");
        add_submenu(machine, keys, "Send &Keys");

        add_sep(machine);
        add_cmd(machine, CommandId::InsertCdImage, "Insert &Disc Image...");
        add_cmd(machine, CommandId::EjectCd, "&Eject Disc");
        add_sep(machine);
        add_cmd(machine, CommandId::SaveSnapshot, "Save &Snapshot");
        add_cmd(machine, CommandId::OpenSnapshots, "Snapshot &Manager...");
        add_cmd(machine, CommandId::Screenshot, "Save S&creenshot...");
        add_sep(machine);
        add_cmd(
            machine,
            CommandId::OpenVmSettings,
            "&VM Settings...\tCtrl+D",
        );
        add_cmd(
            machine,
            CommandId::DuplicateMachine,
            "&Clone Virtual Machine",
        );
        add_cmd(machine, CommandId::RevealMachineFolder, "Open VM &Folder");
        add_sep(machine);
        add_cmd(
            machine,
            CommandId::DeleteMachine,
            "&Delete Virtual Machine...",
        );
        add_submenu(bar, machine, "&Machine");

        let view = CreatePopupMenu()?;
        add_cmd(view, CommandId::ScaleFit, "&Fit to Window");
        add_cmd(view, CommandId::ScaleActual, "&Actual Size (1x)");
        add_cmd(view, CommandId::ScaleDouble, "&Double Size (2x)");
        add_cmd(view, CommandId::ScaleStretch, "&Stretch");
        add_sep(view);
        add_cmd(view, CommandId::FilterLinear, "Smooth (&Linear)");
        add_cmd(view, CommandId::FilterNearest, "Sharp (&Nearest)");
        add_sep(view);
        add_cmd(
            view,
            CommandId::SizeWindowToDisplay,
            "Size Window to D&isplay",
        );
        add_cmd(view, CommandId::ToggleFullscreen, "F&ull Screen\tF11");
        add_sep(view);

        let theme = CreatePopupMenu()?;
        add_cmd(theme, CommandId::ThemeSystem, "Follow &System");
        add_cmd(theme, CommandId::ThemeLight, "&Light");
        add_cmd(theme, CommandId::ThemeDark, "&Dark");
        add_submenu(view, theme, "&Theme");
        add_submenu(bar, view, "&View");

        let tools = CreatePopupMenu()?;
        add_cmd(tools, CommandId::OpenSerialConsole, "&Serial Console...");
        add_cmd(tools, CommandId::ToggleGdbServer, "&GDB Remote Server");
        add_cmd(tools, CommandId::OpenDebugTrace, "Debug &Trace...");
        add_submenu(bar, tools, "&Tools");

        let help = CreatePopupMenu()?;
        add_cmd(help, CommandId::About, "&About RustyPPC");
        add_submenu(bar, help, "&Help");

        Ok(bar)
    }
}

/// Synchronizes enabled/disabled and checked state of every item in a popup menu right before it opens.
pub fn sync_popup_menu(menu: HMENU, ctrl: &AppController) {
    // SAFETY: `menu` is a valid `HMENU` passed by `WM_INITMENUPOPUP`.
    unsafe {
        let count = GetMenuItemCount(Some(menu));
        if count <= 0 {
            return;
        }
        for pos in 0..count {
            let id = GetMenuItemID(menu, pos);
            if let Some(cmd) = id_to_cmd(id) {
                let st = ctrl.command_state(cmd);
                let enable_flags = if st.enabled.is_enabled() {
                    MF_BYCOMMAND | MF_ENABLED
                } else {
                    MF_BYCOMMAND | MF_DISABLED | MF_GRAYED
                };
                let _ = EnableMenuItem(menu, id, enable_flags);
                let check_flags = if st.checked {
                    MF_BYCOMMAND | MF_CHECKED
                } else {
                    MF_BYCOMMAND | MF_UNCHECKED
                };
                let _ = CheckMenuItem(menu, id, check_flags.0);
            }
        }
    }
}

/// Shows a native Win32 popup menu of `commands` at screen coordinates `(screen_x, screen_y)`.
pub fn show_context_menu(
    hwnd: HWND,
    screen_x: i32,
    screen_y: i32,
    commands: &[Option<CommandId>],
    ctrl: &AppController,
) -> Option<CommandId> {
    // SAFETY: Temporary popup menu is destroyed immediately after `TrackPopupMenu` returns.
    unsafe {
        let Ok(popup) = CreatePopupMenu() else {
            return None;
        };
        for item in commands {
            match item {
                Some(cmd) => {
                    add_cmd(popup, *cmd, command_label(*cmd));
                }
                None => add_sep(popup),
            }
        }
        sync_popup_menu(popup, ctrl);
        let picked = TrackPopupMenu(
            popup,
            TPM_LEFTALIGN | TPM_TOPALIGN | TPM_RETURNCMD,
            screen_x,
            screen_y,
            None,
            hwnd,
            None,
        );
        let _ = windows::Win32::UI::WindowsAndMessaging::DestroyMenu(popup);
        if picked.as_bool() {
            id_to_cmd(picked.0 as u32)
        } else {
            None
        }
    }
}

/// Handles `WM_UAHDRAWMENU` and `WM_UAHDRAWMENUITEM` to paint a seamless dark Win32 menu bar.
pub fn handle_dark_menubar_message(
    hwnd: HWND,
    msg: u32,
    _wparam: WPARAM,
    lparam: LPARAM,
    palette: &WinPalette,
) -> Option<LRESULT> {
    if !palette.is_dark {
        return None;
    }
    match msg {
        WM_UAHDRAWMENU => {
            // SAFETY: `lparam` points to `UahMenu` for `WM_UAHDRAWMENU`.
            unsafe {
                let uah = &*(lparam.0 as *const UahMenu);
                let mut mbi = MENUBARINFO {
                    cbSize: std::mem::size_of::<MENUBARINFO>() as u32,
                    ..Default::default()
                };
                if GetMenuBarInfo(hwnd, OBJID_MENU, 0, &raw mut mbi).is_ok() {
                    let mut win_rc = RECT::default();
                    let _ = GetWindowRect(hwnd, &raw mut win_rc);
                    let mut rc = mbi.rcBar;
                    rc.left -= win_rc.left;
                    rc.right -= win_rc.left;
                    rc.top -= win_rc.top;
                    rc.bottom -= win_rc.top;
                    // Cover the 1px light divider strip beneath the menu bar as well.
                    rc.bottom += 1;
                    let brush = CreateSolidBrush(palette.bg_menubar.colorref());
                    FillRect(uah.hdc, &raw const rc, brush);
                    let _ = DeleteObject(brush.into());
                }
            }
            Some(LRESULT(0))
        }
        WM_UAHDRAWMENUITEM => {
            // SAFETY: `lparam` points to `UahDrawMenuItem` for `WM_UAHDRAWMENUITEM`.
            unsafe {
                let item = &*(lparam.0 as *const UahDrawMenuItem);
                let mut buf = [0u16; 64];
                let len = GetMenuStringW(
                    item.um.hmenu,
                    item.umi_position as u32,
                    Some(&mut buf),
                    MF_BYPOSITION,
                );
                let hot = (item.dis_item_state & (ODS_HOTLIGHT.0 | ODS_SELECTED.0)) != 0;
                let inactive = (item.dis_item_state & ODS_INACTIVE.0) != 0;

                let bg = if hot {
                    palette.bg_hover
                } else {
                    palette.bg_menubar
                };
                let fg = if inactive {
                    palette.text_muted
                } else {
                    palette.text_primary
                };

                let brush = CreateSolidBrush(bg.colorref());
                FillRect(item.dis_hdc, &raw const item.dis_rc_item, brush);
                let _ = DeleteObject(brush.into());

                SetBkMode(item.dis_hdc, TRANSPARENT);
                SetTextColor(item.dis_hdc, fg.colorref());
                let mut rc = item.dis_rc_item;
                if len > 0 {
                    let mut flags = DT_CENTER | DT_SINGLELINE | DT_VCENTER;
                    if (item.dis_item_state & ODS_NOACCEL.0) != 0 {
                        flags |= DT_HIDEPREFIX;
                    }
                    DrawTextW(item.dis_hdc, &mut buf[..len as usize], &raw mut rc, flags);
                }
            }
            Some(LRESULT(0))
        }
        _ => None,
    }
}

/// Paints over the 1px bright line Windows draws directly beneath a standard Win32 menu bar.
pub fn paint_menubar_bottom_line(hwnd: HWND, palette: &WinPalette) {
    if !palette.is_dark {
        return;
    }
    // SAFETY: Paints only the 1px bottom border of the menu bar inside the non-client DC.
    unsafe {
        let mut mbi = MENUBARINFO {
            cbSize: std::mem::size_of::<MENUBARINFO>() as u32,
            ..Default::default()
        };
        if GetMenuBarInfo(hwnd, OBJID_MENU, 0, &raw mut mbi).is_ok() {
            let mut win_rc = RECT::default();
            let _ = GetWindowRect(hwnd, &raw mut win_rc);
            let rc = RECT {
                left: mbi.rcBar.left - win_rc.left,
                right: mbi.rcBar.right - win_rc.left,
                top: mbi.rcBar.bottom - win_rc.top,
                bottom: mbi.rcBar.bottom - win_rc.top + 1,
            };
            let hdc = GetWindowDC(Some(hwnd));
            if !hdc.is_invalid() {
                let brush = CreateSolidBrush(palette.border.colorref());
                FillRect(hdc, &raw const rc, brush);
                let _ = DeleteObject(brush.into());
                ReleaseDC(Some(hwnd), hdc);
            }
        }
    }
}

/// Converts client physical pixels to screen coordinates for `TrackPopupMenu`.
pub fn client_to_screen(hwnd: HWND, x: i32, y: i32) -> (i32, i32) {
    let mut pt = POINT { x, y };
    // SAFETY: `pt` is a valid stack `POINT`.
    unsafe {
        let _ = windows::Win32::Graphics::Gdi::ClientToScreen(hwnd, &raw mut pt);
    }
    (pt.x, pt.y)
}

unsafe fn add_cmd(menu: HMENU, cmd: CommandId, label: &str) {
    let wide = to_wide(label);
    // SAFETY: Caller ensures `menu` is valid and `wide` is NUL-terminated.
    unsafe {
        let _ = AppendMenuW(menu, MF_STRING, cmd_to_id(cmd), PCWSTR(wide.as_ptr()));
    }
}

unsafe fn add_sep(menu: HMENU) {
    // SAFETY: Caller ensures `menu` is valid.
    unsafe {
        let _ = AppendMenuW(menu, MF_SEPARATOR, 0, PCWSTR::null());
    }
}

unsafe fn add_submenu(parent: HMENU, sub: HMENU, label: &str) {
    let wide = to_wide(label);
    // SAFETY: Caller ensures `parent` and `sub` are valid `HMENU` handles.
    unsafe {
        let _ = AppendMenuW(parent, MF_POPUP, sub.0 as usize, PCWSTR(wide.as_ptr()));
    }
}

pub fn to_wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain(std::iter::once(0)).collect()
}
