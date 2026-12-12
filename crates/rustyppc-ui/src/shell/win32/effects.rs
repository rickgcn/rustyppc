//! Native Win32 side-effect executor for [`rustyppc_ui::core::controller::Effect`].

use std::path::Path;

use rustyppc_ui::core::controller::{AppAction, AppController, DialogAnswer, Effect, SubWindow};
use windows::Win32::Foundation::{HANDLE, HGLOBAL, HWND};
use windows::Win32::System::DataExchange::{
    CloseClipboard, EmptyClipboard, GetClipboardData, IsClipboardFormatAvailable, OpenClipboard,
    SetClipboardData,
};
use windows::Win32::System::Memory::{GMEM_MOVEABLE, GlobalAlloc, GlobalLock, GlobalUnlock};
use windows::Win32::UI::Controls::{
    TASKDIALOG_BUTTON, TASKDIALOG_COMMON_BUTTON_FLAGS, TASKDIALOGCONFIG, TD_ERROR_ICON,
    TD_INFORMATION_ICON, TD_WARNING_ICON, TDCBF_CANCEL_BUTTON, TDF_ALLOW_DIALOG_CANCELLATION,
    TaskDialogIndirect,
};
use windows::Win32::UI::Shell::ShellExecuteW;
use windows::Win32::UI::WindowsAndMessaging::{
    MB_ICONERROR, MB_ICONINFORMATION, MB_OK, MessageBoxW, PostQuitMessage, SW_SHOWNORMAL,
};
use windows::core::{PCWSTR, w};

use crate::shell::win32::dialogs::{
    run_app_settings_modal, run_new_disk_modal, run_settings_modal, run_wizard_modal,
};
use crate::shell::win32::file_dialog::{pick_folder, pick_open_file, pick_save_file};
use crate::shell::win32::menu::to_wide;
use crate::shell::win32::snapshots::run_snapshots_modal;
use crate::shell::win32::theme::WinPalette;

/// Clipboard format constant for UTF-16 text (`CF_UNICODETEXT`).
const CF_UNICODETEXT: u32 = 13;

/// Callbacks supplied by the main Win32 window for effects that mutate window chrome.
pub struct ShellHooks<'a> {
    pub palette: WinPalette,
    pub on_theme_changed: &'a mut dyn FnMut(),
    pub on_fullscreen_changed: &'a mut dyn FnMut(bool),
    pub on_capture_changed: &'a mut dyn FnMut(bool),
    pub on_resize_to_display: &'a mut dyn FnMut(u32, u32),
    pub on_open_tool: &'a mut dyn FnMut(SubWindow),
    pub on_close_tool: &'a mut dyn FnMut(SubWindow),
}

/// Executes every [`Effect`] emitted by [`AppController`], recursively dispatching follow-up actions.
pub fn execute_effects(
    hwnd: HWND,
    ctrl: &mut AppController,
    effects: Vec<Effect>,
    hooks: &mut ShellHooks<'_>,
) {
    let mut queue = std::collections::VecDeque::from(effects);
    while let Some(effect) = queue.pop_front() {
        match effect {
            Effect::Alert {
                title,
                body,
                is_error,
            } => show_alert(hwnd, &title, &body, is_error),
            Effect::Confirm {
                id,
                title,
                body,
                confirm_label,
                destructive,
            } => {
                let confirmed = show_confirm(hwnd, &title, &body, &confirm_label, destructive);
                let next = ctrl.apply(AppAction::DialogResult(
                    id,
                    DialogAnswer::Confirmed(confirmed),
                ));
                queue.extend(next);
            }
            Effect::PickFile {
                id,
                title,
                initial_dir,
                filter_name,
                extensions,
            } => {
                let picked = pick_open_file(
                    hwnd,
                    &title,
                    initial_dir.as_deref(),
                    filter_name,
                    extensions,
                );
                let next = ctrl.apply(AppAction::DialogResult(id, DialogAnswer::Path(picked)));
                queue.extend(next);
            }
            Effect::PickFolder {
                id,
                title,
                initial_dir,
            } => {
                let picked = pick_folder(hwnd, &title, initial_dir.as_deref());
                let next = ctrl.apply(AppAction::DialogResult(id, DialogAnswer::Path(picked)));
                queue.extend(next);
            }
            Effect::SaveFile {
                id,
                title,
                default_name,
                filter_name,
                extensions,
            } => {
                let picked = pick_save_file(hwnd, &title, &default_name, filter_name, extensions);
                let next = ctrl.apply(AppAction::DialogResult(id, DialogAnswer::Path(picked)));
                queue.extend(next);
            }
            Effect::RevealPath(path) => reveal_path(hwnd, &path),
            Effect::CopyText(text) => copy_to_clipboard(hwnd, &text),
            Effect::ThemeChanged(_) => (hooks.on_theme_changed)(),
            Effect::SetFullscreen(on) => (hooks.on_fullscreen_changed)(on),
            Effect::OpenSubWindow(SubWindow::NewMachineWizard) => {
                run_wizard_modal(hwnd, ctrl, hooks.palette);
            }
            Effect::OpenSubWindow(SubWindow::AppSettings) => {
                let prev_theme = ctrl.theme_mode();
                run_app_settings_modal(hwnd, ctrl, hooks.palette);
                if ctrl.theme_mode() != prev_theme {
                    (hooks.on_theme_changed)();
                }
            }
            Effect::OpenSubWindow(SubWindow::MachineSettings) => {
                run_settings_modal(hwnd, ctrl, hooks.palette);
            }
            Effect::OpenSubWindow(SubWindow::NewDiskDialog) => {
                run_new_disk_modal(hwnd, ctrl, hooks.palette);
            }
            Effect::OpenSubWindow(SubWindow::Snapshots) => {
                run_snapshots_modal(hwnd, ctrl, hooks.palette);
            }
            Effect::OpenSubWindow(sub @ (SubWindow::SerialConsole | SubWindow::DebugTrace)) => {
                (hooks.on_open_tool)(sub);
            }
            Effect::SetCapture(on) => (hooks.on_capture_changed)(on),
            Effect::ResizeWindowToDisplay { guest_w, guest_h } => {
                (hooks.on_resize_to_display)(guest_w, guest_h);
            }
            Effect::CloseSubWindow(sub @ (SubWindow::SerialConsole | SubWindow::DebugTrace)) => {
                (hooks.on_close_tool)(sub);
            }
            Effect::CloseSubWindow(_) => {}
            Effect::Quit => {
                // SAFETY: Standard Win32 quit signal on the UI thread.
                unsafe { PostQuitMessage(0) };
            }
        }
    }
}

/// Shows a Windows 11 native `TaskDialogIndirect` alert (falling back to `MessageBoxW`).
pub fn show_alert(hwnd: HWND, title: &str, body: &str, is_error: bool) {
    let title_w = to_wide(title);
    let body_w = to_wide(body);
    let mut cfg = TASKDIALOGCONFIG {
        cbSize: std::mem::size_of::<TASKDIALOGCONFIG>() as u32,
        hwndParent: hwnd,
        dwFlags: TDF_ALLOW_DIALOG_CANCELLATION,
        dwCommonButtons: TASKDIALOG_COMMON_BUTTON_FLAGS(1), // TDCBF_OK_BUTTON
        pszWindowTitle: w!("RustyPPC"),
        pszMainInstruction: PCWSTR(title_w.as_ptr()),
        pszContent: PCWSTR(body_w.as_ptr()),
        ..Default::default()
    };
    cfg.Anonymous1.pszMainIcon = if is_error {
        TD_ERROR_ICON
    } else {
        TD_INFORMATION_ICON
    };

    // SAFETY: All pointers in `cfg` reference live stack buffers for the duration of the modal call.
    if unsafe { TaskDialogIndirect(&raw const cfg, None, None, None) }.is_err() {
        let flags = MB_OK
            | if is_error {
                MB_ICONERROR
            } else {
                MB_ICONINFORMATION
            };
        // SAFETY: Valid NUL-terminated UTF-16 buffers.
        unsafe {
            let _ = MessageBoxW(
                Some(hwnd),
                PCWSTR(body_w.as_ptr()),
                PCWSTR(title_w.as_ptr()),
                flags,
            );
        }
    }
}

/// Shows a native `TaskDialogIndirect` confirmation dialog with a custom primary button label.
pub fn show_confirm(
    hwnd: HWND,
    title: &str,
    body: &str,
    confirm_label: &str,
    destructive: bool,
) -> bool {
    const ID_CONFIRM: i32 = 100;
    let title_w = to_wide(title);
    let body_w = to_wide(body);
    let btn_w = to_wide(confirm_label);
    let buttons = [TASKDIALOG_BUTTON {
        nButtonID: ID_CONFIRM,
        pszButtonText: PCWSTR(btn_w.as_ptr()),
    }];
    let mut cfg = TASKDIALOGCONFIG {
        cbSize: std::mem::size_of::<TASKDIALOGCONFIG>() as u32,
        hwndParent: hwnd,
        dwFlags: TDF_ALLOW_DIALOG_CANCELLATION,
        dwCommonButtons: TDCBF_CANCEL_BUTTON,
        pszWindowTitle: w!("RustyPPC"),
        pszMainInstruction: PCWSTR(title_w.as_ptr()),
        pszContent: PCWSTR(body_w.as_ptr()),
        cButtons: buttons.len() as u32,
        pButtons: buttons.as_ptr(),
        nDefaultButton: 2, // IDCANCEL by default for safety
        ..Default::default()
    };
    cfg.Anonymous1.pszMainIcon = if destructive {
        TD_WARNING_ICON
    } else {
        TD_INFORMATION_ICON
    };

    let mut pressed = 0i32;
    // SAFETY: All pointers in `cfg` remain valid until `TaskDialogIndirect` returns.
    if unsafe { TaskDialogIndirect(&raw const cfg, Some(&raw mut pressed), None, None) }.is_ok() {
        pressed == ID_CONFIRM
    } else {
        false
    }
}

/// Opens a directory or file in Windows File Explorer.
pub fn reveal_path(hwnd: HWND, path: &Path) {
    let path_w = to_wide(&path.display().to_string());
    // SAFETY: Standard `ShellExecuteW` call with NUL-terminated UTF-16 strings.
    unsafe {
        let _ = ShellExecuteW(
            Some(hwnd),
            w!("open"),
            PCWSTR(path_w.as_ptr()),
            PCWSTR::null(),
            PCWSTR::null(),
            SW_SHOWNORMAL,
        );
    }
}

/// Copies UTF-8 text to the Windows clipboard as `CF_UNICODETEXT`.
pub fn copy_to_clipboard(hwnd: HWND, text: &str) {
    let wide = to_wide(text);
    let bytes = wide.len() * std::mem::size_of::<u16>();
    // SAFETY: Standard Win32 clipboard sequence; ownership of `hmem` transfers to the OS on success.
    unsafe {
        if OpenClipboard(Some(hwnd)).is_err() {
            return;
        }
        let _ = EmptyClipboard();
        if let Ok(hmem) = GlobalAlloc(GMEM_MOVEABLE, bytes) {
            let ptr = GlobalLock(hmem);
            if !ptr.is_null() {
                std::ptr::copy_nonoverlapping(wide.as_ptr(), ptr.cast::<u16>(), wide.len());
                let _ = GlobalUnlock(hmem);
                let _ = SetClipboardData(CF_UNICODETEXT, Some(HANDLE(hmem.0)));
            }
        }
        let _ = CloseClipboard();
    }
}

/// Reads UTF-16 text from the Windows clipboard (`CF_UNICODETEXT`), if available.
pub fn read_clipboard_text(hwnd: HWND) -> Option<String> {
    // SAFETY: Standard Win32 clipboard read sequence; `GlobalLock` pointer stays valid until unlock.
    unsafe {
        if IsClipboardFormatAvailable(CF_UNICODETEXT).is_err() {
            return None;
        }
        if OpenClipboard(Some(hwnd)).is_err() {
            return None;
        }
        let mut result = None;
        if let Ok(handle) = GetClipboardData(CF_UNICODETEXT) {
            let hmem = HGLOBAL(handle.0);
            let ptr = GlobalLock(hmem) as *const u16;
            if !ptr.is_null() {
                let mut len = 0usize;
                while *ptr.add(len) != 0 {
                    len += 1;
                }
                let slice = std::slice::from_raw_parts(ptr, len);
                result = Some(String::from_utf16_lossy(slice));
                let _ = GlobalUnlock(hmem);
            }
        }
        let _ = CloseClipboard();
        result
    }
}
