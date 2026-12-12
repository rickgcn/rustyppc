//! Native Windows 11 desktop shell built directly on Win32, Direct2D, and DirectWrite.

mod dialogs;
mod effects;
mod file_dialog;
mod form_view;
mod gfx;
mod input;
mod layout;
mod menu;
mod snapshots;
mod terminal;
mod theme;
mod tools;

use std::cell::RefCell;
use std::collections::VecDeque;
use std::process::ExitCode;
use std::rc::Rc;
use std::sync::Arc;
use std::sync::atomic::{AtomicIsize, Ordering};

use rustyppc_debug::trace::{TraceFilter, TraceSubsystem};
use rustyppc_devices::input::MouseButton;
use rustyppc_ui::core::controller::{AppAction, AppController, CommandId, SubWindow};
use rustyppc_ui::core::dock::{DockDropTarget, DockSide, hit_test_drop_target};
use rustyppc_ui::core::keymap::PhysicalKey;
use rustyppc_ui::core::runtime::WakeSink;
use rustyppc_ui::core::store::{VmLibrary, WindowGeometry};
use windows::Win32::Foundation::{HWND, LPARAM, LRESULT, RECT, WPARAM};
use windows::Win32::Graphics::Gdi::{
    CreateFontW, CreateSolidBrush, DeleteObject, FONT_CHARSET, FONT_CLIP_PRECISION,
    FONT_OUTPUT_PRECISION, FONT_QUALITY, FW_NORMAL, GetMonitorInfoW, HBRUSH, HDC, HFONT,
    InvalidateRect, MONITOR_DEFAULTTONEAREST, MONITORINFO, MonitorFromWindow, SetBkColor,
    SetTextColor,
};
use windows::Win32::System::Com::{COINIT_APARTMENTTHREADED, CoInitializeEx, CoUninitialize};
use windows::Win32::System::LibraryLoader::GetModuleHandleW;
use windows::Win32::UI::Controls::{
    ICC_STANDARD_CLASSES, INITCOMMONCONTROLSEX, InitCommonControlsEx, TOOLTIPS_CLASSW,
    TTF_IDISHWND, TTF_SUBCLASS, TTM_ACTIVATE, TTM_ADDTOOLW, TTM_POP, TTM_UPDATETIPTEXTW,
    TTS_ALWAYSTIP, TTS_NOPREFIX, TTTOOLINFOW, WM_MOUSELEAVE,
};
use windows::Win32::UI::HiDpi::{
    AdjustWindowRectExForDpi, DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2, GetDpiForWindow,
    SetProcessDpiAwarenessContext,
};
use windows::Win32::UI::Input::KeyboardAndMouse::{
    GetKeyState, ReleaseCapture, SetCapture, SetFocus, TME_LEAVE, TRACKMOUSEEVENT, TrackMouseEvent,
    VK_CONTROL, VK_F11, VK_OEM_COMMA,
};
use windows::Win32::UI::WindowsAndMessaging::{
    CREATESTRUCTW, CS_DBLCLKS, CS_HREDRAW, CS_VREDRAW, CW_USEDEFAULT, CreateWindowExW,
    DefWindowProcW, DestroyWindow, DispatchMessageW, DrawMenuBar, EN_CHANGE, EN_KILLFOCUS,
    EN_SETFOCUS, ES_AUTOHSCROLL, GWL_EXSTYLE, GWL_STYLE, GWLP_USERDATA, GetClientRect, GetMessageW,
    GetSystemMetrics, GetWindowLongPtrW, GetWindowPlacement, GetWindowTextLengthW, GetWindowTextW,
    HMENU, IDC_ARROW, IDC_HAND, IDC_SIZENS, IDC_SIZEWE, IsZoomed, KillTimer, LoadCursorW, MSG,
    MoveWindow, PostMessageW, PostQuitMessage, RegisterClassExW, SM_CXSCREEN, SM_CYSCREEN,
    SW_MAXIMIZE, SW_SHOW, SW_SHOWNORMAL, SWP_FRAMECHANGED, SWP_NOACTIVATE, SWP_NOMOVE,
    SWP_NOOWNERZORDER, SWP_NOSIZE, SWP_NOZORDER, SendMessageW, SetCursor, SetMenu, SetTimer,
    SetWindowLongPtrW, SetWindowPos, ShowWindow, TranslateMessage, WINDOW_EX_STYLE, WINDOW_STYLE,
    WINDOWPLACEMENT, WM_ACTIVATE, WM_APP, WM_CLOSE, WM_COMMAND, WM_CREATE, WM_CTLCOLOREDIT,
    WM_CTLCOLORSTATIC, WM_DESTROY, WM_DPICHANGED, WM_ERASEBKGND, WM_INITMENUPOPUP, WM_INPUT,
    WM_KEYDOWN, WM_KEYUP, WM_KILLFOCUS, WM_LBUTTONDBLCLK, WM_LBUTTONDOWN, WM_LBUTTONUP,
    WM_MBUTTONDOWN, WM_MBUTTONUP, WM_MOUSEMOVE, WM_MOVE, WM_NCACTIVATE, WM_NCPAINT, WM_PAINT,
    WM_PRINTCLIENT, WM_RBUTTONDOWN, WM_RBUTTONUP, WM_SETCURSOR, WM_SETFONT, WM_SETTINGCHANGE,
    WM_SIZE, WM_SYSKEYDOWN, WM_SYSKEYUP, WM_TIMER, WNDCLASSEXW, WS_CHILD, WS_CLIPCHILDREN,
    WS_CLIPSIBLINGS, WS_EX_TOPMOST, WS_OVERLAPPEDWINDOW, WS_POPUP, WS_VISIBLE,
};
use windows::core::{PWSTR, w};

use crate::shell::win32::effects::{ShellHooks, copy_to_clipboard, execute_effects, show_alert};
use crate::shell::win32::form_view::show_popup_choices;
use crate::shell::win32::gfx::{D2dCanvas, RectF};
use crate::shell::win32::input::{
    CaptureGuard, WM_APP_WINKEY, decode_key_lparam, read_raw_mouse_delta, register_raw_mouse,
    scancode_to_physical_key,
};
use crate::shell::win32::layout::{
    CursorKind, FrameLayout, HitTarget, PointerState, SIDEBAR_DEFAULT_W, SIDEBAR_MAX_W,
    SIDEBAR_MIN_W, STATUSBAR_H, TOOLBAR_H, render_main_window,
};
use crate::shell::win32::menu::{
    DynamicMediaMenu, DynamicMenuAction, build_main_menu, client_to_screen,
    handle_dark_menubar_message, id_to_cmd, paint_menubar_bottom_line, show_context_menu,
    sync_popup_menu, to_wide,
};
use crate::shell::win32::theme::{WinPalette, apply_titlebar_dark_mode, set_process_dark_menus};
use crate::shell::win32::tools::{TRACE_LEVELS, ToolActionQueue, ToolWindows, WM_APP_TOOL_ACTION};

const WM_APP_WAKE: u32 = WM_APP + 1;
const TIMER_POLL_ID: usize = 1;
const ID_SEARCH_EDIT: isize = 500;
const EM_SETCUEBANNER: u32 = 0x1501;

const DEFAULT_WIDTH_DIP: f32 = 1160.0;
const DEFAULT_HEIGHT_DIP: f32 = 740.0;

/// Thread-safe [`WakeSink`] that posts `WM_APP_WAKE` to the main Win32 window.
struct Win32Wake {
    hwnd: AtomicIsize,
}

impl Win32Wake {
    const fn new() -> Self {
        Self {
            hwnd: AtomicIsize::new(0),
        }
    }

    fn attach(&self, hwnd: HWND) {
        self.hwnd.store(hwnd.0 as isize, Ordering::Release);
    }

    fn detach(&self) {
        self.hwnd.store(0, Ordering::Release);
    }
}

impl WakeSink for Win32Wake {
    fn wake(&self) {
        let raw = self.hwnd.load(Ordering::Acquire);
        if raw != 0 {
            let hwnd = HWND(raw as *mut std::ffi::c_void);
            // SAFETY: `PostMessageW` is thread-safe and ignored by Windows if `hwnd` is closing.
            unsafe {
                let _ = PostMessageW(Some(hwnd), WM_APP_WAKE, WPARAM(0), LPARAM(0));
            }
        }
    }
}

/// Fullscreen restoration state saved before entering borderless fullscreen.
struct SavedWindowStyle {
    style: isize,
    ex_style: isize,
    rect: RECT,
}

/// Main window state stored in `GWLP_USERDATA`.
struct MainWindowState {
    hwnd: HWND,
    menu: HMENU,
    dynamic_media: DynamicMediaMenu,
    search_edit: HWND,
    tooltip: HWND,
    active_tooltip: Option<String>,
    search_font: HFONT,
    edit_bg_brush: HBRUSH,
    ctrl: AppController,
    palette: WinPalette,
    canvas: D2dCanvas,
    layout: FrameLayout,
    pointer: PointerState,
    capture_guard: CaptureGuard,
    tool_queue: ToolActionQueue,
    tools: ToolWindows,
    last_painted_seq: u64,
    last_running_count: usize,
    sidebar_w: f32,
    tracking_mouse: bool,
    suppress_search_event: bool,
    saved_style: Option<SavedWindowStyle>,
}

impl MainWindowState {
    fn dpi_scale(&self) -> f32 {
        self.canvas.dpi_scale()
    }

    fn client_size_px(&self) -> (u32, u32) {
        let mut rc = RECT::default();
        // SAFETY: Valid `self.hwnd`.
        unsafe {
            let _ = GetClientRect(self.hwnd, &raw mut rc);
        }
        (
            (rc.right - rc.left).max(0) as u32,
            (rc.bottom - rc.top).max(0) as u32,
        )
    }

    fn invalidate(&self) {
        // SAFETY: Requests repaint of the main client area without erasing background.
        unsafe {
            let _ = InvalidateRect(Some(self.hwnd), None, false);
        }
    }

    fn refresh_theme(&mut self) {
        self.palette = WinPalette::resolve(self.ctrl.theme_mode());
        set_process_dark_menus(self.palette.is_dark);
        apply_titlebar_dark_mode(self.hwnd, self.palette.is_dark);
        self.rebuild_edit_brush();
        // SAFETY: Repaints menu bar and frame after dark/light toggle.
        unsafe {
            let _ = DrawMenuBar(self.hwnd);
            let _ = SetWindowPos(
                self.hwnd,
                None,
                0,
                0,
                0,
                0,
                SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_FRAMECHANGED | SWP_NOACTIVATE,
            );
            let _ = InvalidateRect(Some(self.search_edit), None, true);
        }
        self.tools.sync(&self.ctrl, self.palette);
        self.invalidate();
    }

    fn rebuild_edit_brush(&mut self) {
        if !self.edit_bg_brush.0.is_null() {
            // SAFETY: Frees previously created solid brush.
            unsafe {
                let _ = DeleteObject(self.edit_bg_brush.into());
            }
        }
        // SAFETY: Creates a solid brush matching the current palette input surface.
        self.edit_bg_brush = unsafe { CreateSolidBrush(self.palette.bg_input.colorref()) };
    }

    fn rebuild_search_font(&mut self, dpi: f32) {
        if !self.search_font.0.is_null() {
            // SAFETY: Frees previous GDI font before creating a DPI-scaled replacement.
            unsafe {
                let _ = DeleteObject(self.search_font.into());
            }
        }
        let height = -((13.0 * dpi / 96.0).round() as i32);
        // SAFETY: Standard GDI font creation for the native search `EDIT` child control.
        self.search_font = unsafe {
            CreateFontW(
                height,
                0,
                0,
                0,
                FW_NORMAL.0 as i32,
                0,
                0,
                0,
                FONT_CHARSET(0),
                FONT_OUTPUT_PRECISION(0),
                FONT_CLIP_PRECISION(0),
                FONT_QUALITY(5), // CLEARTYPE_QUALITY
                0,
                w!("Segoe UI"),
            )
        };
        if !self.search_edit.0.is_null() && !self.search_font.0.is_null() {
            // SAFETY: Assigns font to the child search box.
            unsafe {
                let _ = SendMessageW(
                    self.search_edit,
                    WM_SETFONT,
                    Some(WPARAM(self.search_font.0 as usize)),
                    Some(LPARAM(1)),
                );
            }
        }
    }

    fn sync_search_control(&self) {
        if self.search_edit.0.is_null() {
            return;
        }
        let r = self.layout.search_edit_rect;
        if self.ctrl.is_fullscreen() || r.w <= 1.0 || r.h <= 1.0 {
            // SAFETY: Hides child search box while in fullscreen mode.
            unsafe {
                let _ = ShowWindow(
                    self.search_edit,
                    windows::Win32::UI::WindowsAndMessaging::SW_HIDE,
                );
            }
            return;
        }
        let s = self.dpi_scale();
        // SAFETY: Repositions child `EDIT` inside the D2D search box frame.
        unsafe {
            let _ = ShowWindow(self.search_edit, SW_SHOW);
            let _ = MoveWindow(
                self.search_edit,
                (r.x * s).round() as i32,
                (r.y * s).round() as i32,
                (r.w * s).round() as i32,
                (r.h * s).round() as i32,
                true,
            );
        }
    }

    fn sync_docked_controls(&mut self) {
        let hiding = self.pointer.dragging_dock_panel.is_some();
        self.tools.sync_docked_rects(
            self.layout.docked_serial_edit_rect,
            self.layout.docked_trace_edit_rect,
            self.dpi_scale(),
            hiding,
        );
    }

    fn apply_fullscreen(&mut self, enable: bool) {
        // SAFETY: Standard Win32 borderless fullscreen toggle.
        unsafe {
            if enable {
                if self.saved_style.is_some() {
                    return;
                }
                let style = GetWindowLongPtrW(self.hwnd, GWL_STYLE);
                let ex_style = GetWindowLongPtrW(self.hwnd, GWL_EXSTYLE);
                let mut rect = RECT::default();
                let _ = windows::Win32::UI::WindowsAndMessaging::GetWindowRect(
                    self.hwnd,
                    &raw mut rect,
                );
                self.saved_style = Some(SavedWindowStyle {
                    style,
                    ex_style,
                    rect,
                });
                let _ = SetMenu(self.hwnd, None);
                SetWindowLongPtrW(
                    self.hwnd,
                    GWL_STYLE,
                    style & !(WS_OVERLAPPEDWINDOW.0 as isize),
                );
                let w = GetSystemMetrics(SM_CXSCREEN);
                let h = GetSystemMetrics(SM_CYSCREEN);
                let _ = SetWindowPos(
                    self.hwnd,
                    None,
                    0,
                    0,
                    w,
                    h,
                    SWP_NOOWNERZORDER | SWP_FRAMECHANGED,
                );
            } else if let Some(saved) = self.saved_style.take() {
                SetWindowLongPtrW(self.hwnd, GWL_STYLE, saved.style);
                SetWindowLongPtrW(self.hwnd, GWL_EXSTYLE, saved.ex_style);
                let _ = SetMenu(self.hwnd, Some(self.menu));
                let _ = SetWindowPos(
                    self.hwnd,
                    None,
                    saved.rect.left,
                    saved.rect.top,
                    saved.rect.right - saved.rect.left,
                    saved.rect.bottom - saved.rect.top,
                    SWP_NOOWNERZORDER | SWP_FRAMECHANGED,
                );
                let _ = DrawMenuBar(self.hwnd);
            }
        }
        self.invalidate();
    }

    fn display_clip_rect_screen(&self) -> RECT {
        let scale = self.dpi_scale();
        let (x0, y0, x1, y1) = if let Some(r) = self.layout.display_rect {
            (
                (r.x * scale).round() as i32,
                (r.y * scale).round() as i32,
                (r.right() * scale).round() as i32,
                (r.bottom() * scale).round() as i32,
            )
        } else {
            let (cw, ch) = self.client_size_px();
            (0, 0, cw as i32, ch as i32)
        };
        let (sx0, sy0) = client_to_screen(self.hwnd, x0, y0);
        let (sx1, sy1) = client_to_screen(self.hwnd, x1.max(x0 + 1), y1.max(y0 + 1));
        RECT {
            left: sx0,
            top: sy0,
            right: sx1,
            bottom: sy1,
        }
    }

    fn apply_capture(&mut self, enable: bool) {
        if enable {
            let clip = self.display_clip_rect_screen();
            self.capture_guard.enter(self.hwnd, clip);
            self.sync_tooltip(None);
        } else {
            self.capture_guard.leave();
        }
        self.invalidate();
    }

    fn resize_window_to_display(&mut self, guest_w: u32, guest_h: u32) {
        if self.ctrl.is_fullscreen() {
            return;
        }
        let scale = self.dpi_scale();
        let dpi = (scale * 96.0).round() as u32;
        let factor = if self.ctrl.command_state(CommandId::ScaleActual).checked {
            1.0
        } else if self.ctrl.command_state(CommandId::ScaleDouble).checked {
            2.0
        } else {
            scale
        };
        let disp_w = ((guest_w as f32) * factor).round() as i32;
        let disp_h = ((guest_h as f32) * factor).round() as i32;
        let client_w = (self.sidebar_w * scale).round() as i32 + disp_w;
        let client_h = ((TOOLBAR_H + STATUSBAR_H) * scale).round() as i32 + disp_h;

        // SAFETY: Computes outer window frame size for exact client dimensions at current DPI.
        unsafe {
            let style = WINDOW_STYLE(GetWindowLongPtrW(self.hwnd, GWL_STYLE) as u32);
            let ex_style = WINDOW_EX_STYLE(GetWindowLongPtrW(self.hwnd, GWL_EXSTYLE) as u32);
            let mut rc = RECT {
                left: 0,
                top: 0,
                right: client_w,
                bottom: client_h,
            };
            let _ = AdjustWindowRectExForDpi(&raw mut rc, style, true, ex_style, dpi);
            let mut target_w = rc.right - rc.left;
            let mut target_h = rc.bottom - rc.top;

            let mut mi = MONITORINFO {
                cbSize: std::mem::size_of::<MONITORINFO>() as u32,
                ..Default::default()
            };
            let mon = MonitorFromWindow(self.hwnd, MONITOR_DEFAULTTONEAREST);
            if GetMonitorInfoW(mon, &raw mut mi).as_bool() {
                let wa_w = (mi.rcWork.right - mi.rcWork.left).max(640);
                let wa_h = (mi.rcWork.bottom - mi.rcWork.top).max(480);
                target_w = target_w.min(wa_w);
                target_h = target_h.min(wa_h);
            }
            let _ = SetWindowPos(
                self.hwnd,
                None,
                0,
                0,
                target_w,
                target_h,
                SWP_NOMOVE | SWP_NOZORDER | SWP_NOACTIVATE,
            );
        }
        self.invalidate();
    }

    fn dispatch(&mut self, action: AppAction) {
        let is_power_off = matches!(action, AppAction::Command(CommandId::PowerOff));
        let effects = self.ctrl.apply(action);
        if is_power_off {
            self.canvas.invalidate_png_cache();
        }
        self.run_effects(effects);
        self.tools.sync(&self.ctrl, self.palette);
        self.invalidate();
    }

    fn run_effects(&mut self, effects: Vec<rustyppc_ui::core::controller::Effect>) {
        if effects.is_empty() {
            return;
        }
        let mut theme_dirty = false;
        let mut fullscreen_change: Option<bool> = None;
        let mut capture_change: Option<bool> = None;
        let mut resize_req: Option<(u32, u32)> = None;
        let mut open_tools: Vec<SubWindow> = Vec::new();
        let mut close_tools: Vec<SubWindow> = Vec::new();
        let hwnd = self.hwnd;
        let palette = self.palette;
        {
            let mut hooks = ShellHooks {
                palette,
                on_theme_changed: &mut || {
                    theme_dirty = true;
                },
                on_fullscreen_changed: &mut |on| {
                    fullscreen_change = Some(on);
                },
                on_capture_changed: &mut |on| {
                    capture_change = Some(on);
                },
                on_resize_to_display: &mut |w, h| {
                    resize_req = Some((w, h));
                },
                on_open_tool: &mut |sub| {
                    open_tools.push(sub);
                },
                on_close_tool: &mut |sub| {
                    close_tools.push(sub);
                },
            };
            execute_effects(hwnd, &mut self.ctrl, effects, &mut hooks);
        }
        if theme_dirty {
            self.refresh_theme();
        }
        if let Some(on) = fullscreen_change {
            self.apply_fullscreen(on);
        }
        if let Some((w, h)) = resize_req {
            self.resize_window_to_display(w, h);
        }
        if let Some(on) = capture_change {
            self.apply_capture(on);
        }
        for sub in close_tools {
            match sub {
                SubWindow::SerialConsole => self.tools.close_serial(),
                SubWindow::DebugTrace => self.tools.close_trace(),
                _ => {}
            }
        }
        for sub in open_tools {
            match sub {
                SubWindow::SerialConsole => self.tools.open_serial(&self.ctrl, self.palette),
                SubWindow::DebugTrace => self.tools.open_trace(&self.ctrl, self.palette),
                _ => {}
            }
        }
    }

    fn paint(&mut self, hdc: HDC) -> bool {
        let (w_px, h_px) = self.client_size_px();
        if w_px == 0 || h_px == 0 {
            return false;
        }
        if !self
            .canvas
            .begin_draw(hdc, w_px, h_px, self.palette.bg_canvas)
        {
            return false;
        }
        let scale = self.dpi_scale();
        let w_dip = (w_px as f32) / scale;
        let h_dip = (h_px as f32) / scale;
        let new_layout = render_main_window(
            &mut self.canvas,
            &self.ctrl,
            &self.palette,
            &self.pointer,
            w_dip,
            h_dip,
            self.sidebar_w,
            self.ctrl.is_fullscreen(),
        );
        self.canvas.end_draw();

        let search_moved = new_layout.search_edit_rect != self.layout.search_edit_rect;
        self.layout = new_layout;
        search_moved
    }

    fn sync_tooltip(&mut self, next: Option<String>) {
        if self.active_tooltip == next || self.tooltip.0.is_null() {
            return;
        }
        self.active_tooltip = next.clone();
        // SAFETY: Updates the single registered tool bound to `self.hwnd` on the native tooltip.
        unsafe {
            let _ = SendMessageW(self.tooltip, TTM_POP, None, None);
            if let Some(text) = next {
                let mut wide = to_wide(&text);
                let ti = TTTOOLINFOW {
                    cbSize: std::mem::size_of::<TTTOOLINFOW>() as u32,
                    uFlags: TTF_IDISHWND | TTF_SUBCLASS,
                    hwnd: self.hwnd,
                    uId: self.hwnd.0 as usize,
                    lpszText: PWSTR(wide.as_mut_ptr()),
                    ..Default::default()
                };
                let _ = SendMessageW(
                    self.tooltip,
                    TTM_UPDATETIPTEXTW,
                    None,
                    Some(LPARAM((&raw const ti) as isize)),
                );
                let _ = SendMessageW(self.tooltip, TTM_ACTIVATE, Some(WPARAM(1)), None);
            } else {
                let _ = SendMessageW(self.tooltip, TTM_ACTIVATE, Some(WPARAM(0)), None);
            }
        }
    }

    fn save_geometry(&mut self) {
        if self.ctrl.is_fullscreen() {
            return;
        }
        let mut wp = WINDOWPLACEMENT {
            length: std::mem::size_of::<WINDOWPLACEMENT>() as u32,
            ..Default::default()
        };
        // SAFETY: Standard `GetWindowPlacement` query for restoring normal bounds + maximized flag.
        if unsafe { GetWindowPlacement(self.hwnd, &raw mut wp) }.is_ok() {
            let rc = wp.rcNormalPosition;
            let maximized = unsafe { IsZoomed(self.hwnd) }.as_bool();
            let geom = WindowGeometry {
                x: rc.left,
                y: rc.top,
                width: (rc.right - rc.left).max(640) as u32,
                height: (rc.bottom - rc.top).max(480) as u32,
                maximized,
            };
            let _ = self.ctrl.apply(AppAction::WindowGeometryChanged(geom));
        }
    }
}

impl Drop for MainWindowState {
    fn drop(&mut self) {
        // SAFETY: Frees GDI handles owned by the window state.
        unsafe {
            if !self.search_font.0.is_null() {
                let _ = DeleteObject(self.search_font.into());
            }
            if !self.edit_bg_brush.0.is_null() {
                let _ = DeleteObject(self.edit_bg_brush.into());
            }
        }
    }
}

/// Launches the native Win32 VM Manager event loop.
pub fn run() -> ExitCode {
    // SAFETY: Enable Per-Monitor DPI v2, single-threaded COM, and Common Controls v6 on the UI thread.
    unsafe {
        let _ = SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
        let _ = CoInitializeEx(None, COINIT_APARTMENTTHREADED);
        let icc = INITCOMMONCONTROLSEX {
            dwSize: std::mem::size_of::<INITCOMMONCONTROLSEX>() as u32,
            dwICC: ICC_STANDARD_CLASSES,
        };
        let _ = InitCommonControlsEx(&raw const icc);
    }

    let exit = run_inner();

    // SAFETY: Pairs with `CoInitializeEx` above.
    unsafe {
        CoUninitialize();
    }
    exit
}

fn run_inner() -> ExitCode {
    let wake = Arc::new(Win32Wake::new());
    let ctrl = match AppController::new(VmLibrary::default_root(), wake.clone()) {
        Ok(c) => c,
        Err(err) => {
            show_alert(HWND::default(), "RustyPPC Startup Error", &err, true);
            return ExitCode::FAILURE;
        }
    };

    let palette = WinPalette::resolve(ctrl.theme_mode());
    set_process_dark_menus(palette.is_dark);

    // SAFETY: Standard Win32 window class registration and creation on the main UI thread.
    unsafe {
        let Ok(hinstance) = GetModuleHandleW(None) else {
            return ExitCode::FAILURE;
        };
        let class_name = w!("RustyPPC.MainWindow");
        let wc = WNDCLASSEXW {
            cbSize: std::mem::size_of::<WNDCLASSEXW>() as u32,
            style: CS_HREDRAW | CS_VREDRAW | CS_DBLCLKS,
            lpfnWndProc: Some(wnd_proc),
            hInstance: hinstance.into(),
            hCursor: LoadCursorW(None, IDC_ARROW).unwrap_or_default(),
            lpszClassName: class_name,
            ..Default::default()
        };
        if RegisterClassExW(&raw const wc) == 0 {
            return ExitCode::FAILURE;
        }

        let Ok(menus) = build_main_menu() else {
            return ExitCode::FAILURE;
        };
        let menu = menus.bar;

        let saved_geom = ctrl.saved_window_geometry();
        let (x, y, w, h, start_maximized) = if let Some(g) = saved_geom {
            (
                g.x,
                g.y,
                g.width.max(720) as i32,
                g.height.max(520) as i32,
                g.maximized,
            )
        } else {
            (
                CW_USEDEFAULT,
                CW_USEDEFAULT,
                DEFAULT_WIDTH_DIP as i32,
                DEFAULT_HEIGHT_DIP as i32,
                false,
            )
        };

        let mut init_box = Box::new(InitPayload {
            ctrl,
            palette,
            menu,
            dynamic_media: menus.media,
        });
        let init_ptr = (&raw mut *init_box).cast::<std::ffi::c_void>();

        let Ok(hwnd) = CreateWindowExW(
            Default::default(),
            class_name,
            w!("RustyPPC"),
            WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
            x,
            y,
            w,
            h,
            None,
            Some(menu),
            Some(hinstance.into()),
            Some(init_ptr),
        ) else {
            return ExitCode::FAILURE;
        };

        // Ownership of `init_box` moved inside `WM_CREATE` if creation succeeded.
        std::mem::forget(init_box);
        wake.attach(hwnd);

        // Size & center cleanly against the window's actual monitor DPI when no saved geometry exists.
        if saved_geom.is_none() {
            let scale = (GetDpiForWindow(hwnd).max(96) as f32) / 96.0;
            let mut mi = MONITORINFO {
                cbSize: std::mem::size_of::<MONITORINFO>() as u32,
                ..Default::default()
            };
            let mon = MonitorFromWindow(hwnd, MONITOR_DEFAULTTONEAREST);
            let (wa_l, wa_t, wa_w, wa_h) = if GetMonitorInfoW(mon, &raw mut mi).as_bool() {
                let rc = mi.rcWork;
                (rc.left, rc.top, rc.right - rc.left, rc.bottom - rc.top)
            } else {
                (
                    0,
                    0,
                    GetSystemMetrics(SM_CXSCREEN),
                    GetSystemMetrics(SM_CYSCREEN),
                )
            };
            let target_w = ((DEFAULT_WIDTH_DIP * scale).round() as i32).min(wa_w - 48);
            let target_h = ((DEFAULT_HEIGHT_DIP * scale).round() as i32).min(wa_h - 48);
            let target_x = wa_l + (wa_w - target_w) / 2;
            let target_y = wa_t + (wa_h - target_h) / 2;
            let _ = SetWindowPos(
                hwnd,
                None,
                target_x,
                target_y,
                target_w,
                target_h,
                SWP_NOZORDER | SWP_NOACTIVATE,
            );
        }

        let _ = ShowWindow(
            hwnd,
            if start_maximized {
                SW_MAXIMIZE
            } else {
                SW_SHOWNORMAL
            },
        );
        let _ = SetTimer(Some(hwnd), TIMER_POLL_ID, 100, None);

        let mut msg = MSG::default();
        while GetMessageW(&raw mut msg, None, 0, 0).as_bool() {
            let _ = TranslateMessage(&raw const msg);
            DispatchMessageW(&raw const msg);
        }

        wake.detach();
        let _ = KillTimer(Some(hwnd), TIMER_POLL_ID);
    }

    ExitCode::SUCCESS
}

struct InitPayload {
    ctrl: AppController,
    palette: WinPalette,
    menu: HMENU,
    dynamic_media: DynamicMediaMenu,
}

unsafe extern "system" fn wnd_proc(
    hwnd: HWND,
    msg: u32,
    wparam: WPARAM,
    lparam: LPARAM,
) -> LRESULT {
    if msg == WM_CREATE {
        // SAFETY: `lparam` points to `CREATESTRUCTW` whose `lpCreateParams` is `InitPayload`.
        unsafe {
            let cs = &*(lparam.0 as *const CREATESTRUCTW);
            let payload = Box::from_raw(cs.lpCreateParams.cast::<InitPayload>());
            let dpi = GetDpiForWindow(hwnd).max(96) as f32;
            apply_titlebar_dark_mode(hwnd, payload.palette.is_dark);

            let Ok(canvas) = D2dCanvas::new(hwnd, dpi) else {
                return LRESULT(-1);
            };

            let search_edit = create_search_edit(hwnd);
            let tooltip = create_tooltip(hwnd);
            register_raw_mouse(hwnd);
            let edit_bg_brush = CreateSolidBrush(payload.palette.bg_input.colorref());
            let tool_queue: ToolActionQueue = Rc::new(RefCell::new(VecDeque::new()));
            let tools = ToolWindows::new(hwnd, Rc::clone(&tool_queue), dpi, payload.palette);
            let mut state = Box::new(MainWindowState {
                hwnd,
                menu: payload.menu,
                dynamic_media: payload.dynamic_media,
                search_edit,
                tooltip,
                active_tooltip: None,
                search_font: HFONT::default(),
                edit_bg_brush,
                ctrl: payload.ctrl,
                palette: payload.palette,
                canvas,
                layout: FrameLayout::default(),
                pointer: PointerState::default(),
                capture_guard: CaptureGuard::default(),
                tool_queue,
                tools,
                last_painted_seq: 0,
                last_running_count: 0,
                sidebar_w: SIDEBAR_DEFAULT_W,
                tracking_mouse: false,
                suppress_search_event: false,
                saved_style: None,
            });
            state.rebuild_search_font(dpi);
            SetWindowLongPtrW(hwnd, GWLP_USERDATA, Box::into_raw(state) as isize);
        }
        return LRESULT(0);
    }

    // SAFETY: Retrieves the `MainWindowState` pointer stored during `WM_CREATE`.
    let state_ptr = unsafe { GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut MainWindowState };
    if state_ptr.is_null() {
        // SAFETY: Default handling before `WM_CREATE` or after `WM_DESTROY`.
        return unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) };
    }
    // SAFETY: Valid single-threaded UI pointer alive until `WM_DESTROY`.
    let st = unsafe { &mut *state_ptr };

    if let Some(res) = handle_dark_menubar_message(hwnd, msg, wparam, lparam, &st.palette) {
        return res;
    }

    match msg {
        WM_ERASEBKGND => LRESULT(1),
        WM_PAINT => {
            // SAFETY: Standard `BeginPaint`/`EndPaint` bracketing Direct2D DC rendering.
            let search_moved = unsafe {
                let mut ps = Default::default();
                let hdc = windows::Win32::Graphics::Gdi::BeginPaint(hwnd, &raw mut ps);
                let moved = st.paint(hdc);
                let _ = windows::Win32::Graphics::Gdi::EndPaint(hwnd, &raw const ps);
                moved
            };
            if search_moved {
                st.sync_search_control();
            }
            st.sync_docked_controls();
            LRESULT(0)
        }
        WM_PRINTCLIENT => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            let _ = st.paint(hdc);
            LRESULT(0)
        }
        WM_NCPAINT | WM_NCACTIVATE => {
            // SAFETY: Let Windows draw standard frame, then overpaint the bright 1px menu divider.
            let res = unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) };
            paint_menubar_bottom_line(hwnd, &st.palette);
            res
        }
        WM_SIZE | WM_MOVE => {
            if st.capture_guard.is_active() {
                let clip = st.display_clip_rect_screen();
                st.capture_guard.enter(hwnd, clip);
            }
            if msg == WM_SIZE {
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_DPICHANGED => {
            let new_dpi = (wparam.0 & 0xFFFF) as f32;
            st.canvas.set_dpi(new_dpi);
            st.rebuild_search_font(new_dpi);
            st.tools.on_dpi_changed(new_dpi);
            // SAFETY: `lparam` points to Windows' suggested DPI-scaled `RECT`.
            unsafe {
                let rc = &*(lparam.0 as *const RECT);
                let _ = SetWindowPos(
                    hwnd,
                    None,
                    rc.left,
                    rc.top,
                    rc.right - rc.left,
                    rc.bottom - rc.top,
                    SWP_NOZORDER | SWP_NOACTIVATE,
                );
            }
            st.invalidate();
            LRESULT(0)
        }
        WM_SETTINGCHANGE => {
            st.refresh_theme();
            LRESULT(0)
        }
        WM_CTLCOLOREDIT | WM_CTLCOLORSTATIC => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            // SAFETY: Sets Fluent foreground and background colors for child `EDIT` controls.
            unsafe {
                SetTextColor(hdc, st.palette.text_primary.colorref());
                SetBkColor(hdc, st.palette.bg_input.colorref());
            }
            LRESULT(st.edit_bg_brush.0 as isize)
        }
        WM_INITMENUPOPUP => {
            let hmenu = HMENU(wparam.0 as *mut std::ffi::c_void);
            st.dynamic_media.sync_if_machine_menu(hmenu, &st.ctrl);
            sync_popup_menu(hmenu, &st.ctrl);
            LRESULT(0)
        }
        WM_COMMAND => {
            let ctrl_id = (wparam.0 & 0xFFFF) as u32;
            let notif = ((wparam.0 >> 16) & 0xFFFF) as u32;
            if ctrl_id == ID_SEARCH_EDIT as u32 {
                match notif {
                    EN_CHANGE if !st.suppress_search_event => {
                        let text = read_window_text(st.search_edit);
                        st.dispatch(AppAction::SearchChanged(text));
                    }
                    EN_SETFOCUS => {
                        st.pointer.search_focused = true;
                        st.invalidate();
                    }
                    EN_KILLFOCUS => {
                        st.pointer.search_focused = false;
                        st.invalidate();
                    }
                    _ => {}
                }
                return LRESULT(0);
            }
            if let Some(action) = st.dynamic_media.resolve(ctrl_id) {
                match action {
                    DynamicMenuAction::InsertMedia(slot_id) => {
                        st.dispatch(AppAction::InsertMediaSlot(slot_id));
                    }
                    DynamicMenuAction::EjectMedia(slot_id) => {
                        st.dispatch(AppAction::EjectMediaSlot(slot_id));
                    }
                }
                return LRESULT(0);
            }
            if let Some(cmd) = id_to_cmd(ctrl_id) {
                st.dispatch(AppAction::Command(cmd));
                return LRESULT(0);
            }
            // SAFETY: Unhandled command forwarded to default proc.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_MOUSEMOVE => {
            if st.ctrl.is_captured() {
                return LRESULT(0);
            }
            if !st.tracking_mouse {
                let mut tme = TRACKMOUSEEVENT {
                    cbSize: std::mem::size_of::<TRACKMOUSEEVENT>() as u32,
                    dwFlags: TME_LEAVE,
                    hwndTrack: hwnd,
                    dwHoverTime: 0,
                };
                // SAFETY: Registers `WM_MOUSELEAVE` once per hover entry.
                unsafe {
                    let _ = TrackMouseEvent(&raw mut tme);
                }
                st.tracking_mouse = true;
            }
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            st.pointer.mouse_x = x_dip;
            st.pointer.mouse_y = y_dip;

            if st.pointer.dragging_splitter {
                let (w_px, _) = st.client_size_px();
                let w_dip = (w_px as f32) / st.dpi_scale();
                let max_w = SIDEBAR_MAX_W.min((w_dip - 320.0).max(SIDEBAR_MIN_W));
                let next_w = x_dip.clamp(SIDEBAR_MIN_W, max_w);
                if (next_w - st.sidebar_w).abs() >= 0.5 {
                    st.sidebar_w = next_w;
                    st.invalidate();
                }
                return LRESULT(0);
            }

            if let Some(side) = st.pointer.dragging_dock_splitter {
                if let Some(ws) = st.layout.right_workspace_rect {
                    let raw = match side {
                        DockSide::Left => x_dip - ws.x,
                        DockSide::Right => ws.right() - x_dip,
                        DockSide::Top => y_dip - ws.y,
                        DockSide::Bottom => ws.bottom() - y_dip,
                    };
                    let size_dip = raw.round().max(0.0) as u32;
                    if st.ctrl.dock().zone(side).size_dip != size_dip {
                        st.dispatch(AppAction::DockResizeSide { side, size_dip });
                    }
                }
                return LRESULT(0);
            }

            if let Some((panel, sx, sy)) = st.pointer.pending_dock_drag
                && (x_dip - sx).hypot(y_dip - sy) >= 6.0
            {
                st.pointer.pending_dock_drag = None;
                st.pointer.dragging_dock_panel = Some(panel);
            }

            if let Some(panel) = st.pointer.dragging_dock_panel {
                if let Some(ref solved) = st.layout.solved_dock {
                    st.pointer.dock_drop_preview =
                        Some(hit_test_drop_target(solved, panel, x_dip, y_dip));
                }
                st.sync_docked_controls();
                st.invalidate();
                return LRESULT(0);
            }

            let hit = st.layout.hit_test(x_dip, y_dip);
            let next_hover = hit.map(|h| h.target.clone());
            let next_tip = hit.and_then(|h| h.tooltip.clone());
            st.sync_tooltip(next_tip);
            if next_hover != st.pointer.hovered {
                st.pointer.hovered = next_hover;
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_MOUSELEAVE => {
            st.tracking_mouse = false;
            st.sync_tooltip(None);
            if st.pointer.hovered.is_some() {
                st.pointer.hovered = None;
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_SETCURSOR => {
            if st.ctrl.is_captured() {
                // SAFETY: Keeps host cursor hidden while captured.
                unsafe {
                    SetCursor(None);
                }
                return LRESULT(1);
            }
            if (lparam.0 & 0xFFFF) == 1 {
                let cursor_kind = if st.pointer.dragging_splitter {
                    CursorKind::SizeWE
                } else if let Some(side) = st.pointer.dragging_dock_splitter {
                    if side.is_horizontal() {
                        CursorKind::SizeWE
                    } else {
                        CursorKind::SizeNS
                    }
                } else if st.pointer.dragging_dock_panel.is_some() {
                    CursorKind::Hand
                } else {
                    st.layout
                        .hit_test(st.pointer.mouse_x, st.pointer.mouse_y)
                        .map_or(CursorKind::Arrow, |h| h.cursor)
                };
                let cursor_id = match cursor_kind {
                    CursorKind::Arrow => IDC_ARROW,
                    CursorKind::Hand => IDC_HAND,
                    CursorKind::SizeWE => IDC_SIZEWE,
                    CursorKind::SizeNS => IDC_SIZENS,
                };
                // SAFETY: Sets standard OS cursor.
                unsafe {
                    if let Ok(cur) = LoadCursorW(None, cursor_id) {
                        SetCursor(Some(cur));
                        return LRESULT(1);
                    }
                }
            }
            // SAFETY: Default cursor for non-client borders/title bar.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_INPUT => {
            if st.ctrl.is_captured()
                && let Some((dx, dy)) = read_raw_mouse_delta(lparam)
            {
                // Avoid triggering a full D2D repaint on every high-rate Raw Input delta;
                // ADB LED activity is refreshed by the periodic UI timer / frame wake.
                let effects = st.ctrl.apply(AppAction::MouseMotion {
                    dx: f64::from(dx),
                    dy: f64::from(dy),
                });
                st.run_effects(effects);
            }
            LRESULT(0)
        }
        WM_LBUTTONDOWN => {
            if st.ctrl.is_captured() {
                st.dispatch(AppAction::MouseButton {
                    button: MouseButton::Left,
                    pressed: true,
                });
                return LRESULT(0);
            }
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if let Some(hit) = st.layout.hit_test(x_dip, y_dip).cloned()
                && hit.enabled
            {
                match hit.target {
                    HitTarget::DisplayArea => {
                        // SAFETY: Focuses the main window before entering keyboard/mouse capture.
                        unsafe {
                            let _ = SetFocus(Some(hwnd));
                        }
                        st.dispatch(AppAction::RequestCapture(true));
                    }
                    HitTarget::Splitter => {
                        st.pointer.dragging_splitter = true;
                        // SAFETY: Captures pointer until `WM_LBUTTONUP` while dragging splitter.
                        unsafe {
                            let _ = SetCapture(hwnd);
                        }
                    }
                    HitTarget::DockSplitter(side) => {
                        st.pointer.dragging_dock_splitter = Some(side);
                        // SAFETY: Captures pointer until `WM_LBUTTONUP` while resizing dock zone.
                        unsafe {
                            let _ = SetCapture(hwnd);
                        }
                    }
                    HitTarget::DockTab { side, panel } => {
                        st.dispatch(AppAction::DockSelectTab { side, panel });
                        st.pointer.pending_dock_drag = Some((panel, x_dip, y_dip));
                        // SAFETY: Captures pointer to distinguish click vs tab drag-and-drop.
                        unsafe {
                            let _ = SetCapture(hwnd);
                        }
                    }
                    HitTarget::SelectVm(slug) => {
                        st.dispatch(AppAction::SelectVm(slug));
                    }
                    other => {
                        st.pointer.pressed = Some(other);
                        // SAFETY: Captures pointer to pair with `WM_LBUTTONUP`.
                        unsafe {
                            let _ = SetCapture(hwnd);
                        }
                        st.invalidate();
                    }
                }
            }
            LRESULT(0)
        }
        WM_LBUTTONUP => {
            if st.ctrl.is_captured() {
                st.dispatch(AppAction::MouseButton {
                    button: MouseButton::Left,
                    pressed: false,
                });
                return LRESULT(0);
            }
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if st.pointer.dragging_splitter {
                st.pointer.dragging_splitter = false;
                // SAFETY: Releases splitter pointer capture.
                unsafe {
                    let _ = ReleaseCapture();
                }
                st.invalidate();
                return LRESULT(0);
            }
            if st.pointer.dragging_dock_splitter.take().is_some() {
                // SAFETY: Releases dock splitter pointer capture.
                unsafe {
                    let _ = ReleaseCapture();
                }
                st.invalidate();
                return LRESULT(0);
            }
            if let Some(panel) = st.pointer.dragging_dock_panel.take() {
                let preview = st.pointer.dock_drop_preview.take();
                st.pointer.pending_dock_drag = None;
                // SAFETY: Releases tab drag pointer capture.
                unsafe {
                    let _ = ReleaseCapture();
                }
                if let Some(p) = preview {
                    st.dispatch(AppAction::DockMovePanel {
                        panel,
                        target: p.target,
                    });
                }
                st.sync_docked_controls();
                st.invalidate();
                return LRESULT(0);
            }
            if st.pointer.pending_dock_drag.take().is_some() {
                // SAFETY: Releases pointer capture from short tab click.
                unsafe {
                    let _ = ReleaseCapture();
                }
                st.invalidate();
                return LRESULT(0);
            }
            if let Some(pressed) = st.pointer.pressed.take() {
                // SAFETY: Releases button pointer capture.
                unsafe {
                    let _ = ReleaseCapture();
                }
                if let Some(hit) = st.layout.hit_test(x_dip, y_dip).cloned()
                    && hit.enabled
                    && hit.target == pressed
                {
                    match hit.target {
                        HitTarget::Command(cmd) | HitTarget::StatusLed { cmd, .. } => {
                            st.dispatch(AppAction::Command(cmd));
                        }
                        HitTarget::InsertMediaSlot(slot_id) => {
                            st.dispatch(AppAction::InsertMediaSlot(slot_id));
                        }
                        HitTarget::EjectMediaSlot(slot_id) => {
                            st.dispatch(AppAction::EjectMediaSlot(slot_id));
                        }
                        HitTarget::CommandDropdown { commands, .. } => {
                            let scale = st.dpi_scale();
                            let (sx, sy) = client_to_screen(
                                hwnd,
                                (hit.rect.x * scale).round() as i32,
                                (hit.rect.bottom() * scale).round() as i32,
                            );
                            let items: Vec<Option<CommandId>> =
                                commands.into_iter().map(Some).collect();
                            if let Some(cmd) = show_context_menu(hwnd, sx, sy, &items, &st.ctrl) {
                                st.dispatch(AppAction::Command(cmd));
                            }
                        }
                        HitTarget::DockPopOut(panel) => {
                            st.dispatch(AppAction::DockMovePanel {
                                panel,
                                target: DockDropTarget::Float,
                            });
                        }
                        HitTarget::DockClose(panel) => {
                            st.dispatch(AppAction::DockClosePanel(panel));
                        }
                        HitTarget::DockSerialCopy => {
                            if let Some(sel) = st.tools.docked_serial_selected_text() {
                                copy_to_clipboard(hwnd, &sel);
                            } else if let Some(live) = st.ctrl.selected_live() {
                                copy_to_clipboard(hwnd, &live.serial_text_cache);
                            }
                        }
                        HitTarget::DockSerialClear => {
                            st.dispatch(AppAction::SerialClear);
                        }
                        HitTarget::DockTraceTogglePause => {
                            st.dispatch(AppAction::TraceTogglePause);
                        }
                        HitTarget::DockTraceClear => {
                            st.dispatch(AppAction::TraceClear);
                        }
                        HitTarget::DockTraceExport => {
                            st.dispatch(AppAction::TraceExport);
                        }
                        HitTarget::DockTraceCopy => {
                            if let Some(live) = st.ctrl.selected_live() {
                                copy_to_clipboard(hwnd, &live.trace_channel.dump_string());
                            }
                        }
                        HitTarget::DockTraceLevel if st.ctrl.selected_profile().is_some() => {
                            let filter = st.ctrl.selected_trace_filter();
                            let labels: Vec<String> =
                                TRACE_LEVELS.iter().map(|(_, s)| (*s).to_owned()).collect();
                            let cur_idx = TRACE_LEVELS
                                .iter()
                                .position(|(l, _)| *l == filter.max_level)
                                .unwrap_or(2);
                            if let Some(idx) = show_popup_choices(
                                hwnd,
                                hit.rect,
                                st.dpi_scale(),
                                &labels,
                                Some(cur_idx),
                            ) {
                                let mut next = filter;
                                next.max_level = TRACE_LEVELS[idx].0;
                                st.dispatch(AppAction::TraceSetFilter(next));
                            }
                        }
                        HitTarget::DockTraceAll if st.ctrl.selected_profile().is_some() => {
                            let next = TraceFilter::new(
                                TraceSubsystem::ALL,
                                st.ctrl.selected_trace_filter().max_level,
                            );
                            st.dispatch(AppAction::TraceSetFilter(next));
                        }
                        HitTarget::DockTraceNone if st.ctrl.selected_profile().is_some() => {
                            let next = TraceFilter::new(
                                TraceSubsystem::NONE,
                                st.ctrl.selected_trace_filter().max_level,
                            );
                            st.dispatch(AppAction::TraceSetFilter(next));
                        }
                        HitTarget::DockTraceSub(sub) if st.ctrl.selected_profile().is_some() => {
                            let mut next = st.ctrl.selected_trace_filter();
                            next.subsystems = if next.subsystems.contains(sub) {
                                next.subsystems.without(sub)
                            } else {
                                next.subsystems.union(sub)
                            };
                            st.dispatch(AppAction::TraceSetFilter(next));
                        }
                        _ => {}
                    }
                }
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_LBUTTONDBLCLK => {
            if st.ctrl.is_captured() {
                st.dispatch(AppAction::MouseButton {
                    button: MouseButton::Left,
                    pressed: true,
                });
                return LRESULT(0);
            }
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if let Some(hit) = st.layout.hit_test(x_dip, y_dip).cloned()
                && let HitTarget::SelectVm(slug) = hit.target
            {
                st.dispatch(AppAction::SelectVm(slug));
                if st
                    .ctrl
                    .command_state(CommandId::PowerOn)
                    .enabled
                    .is_enabled()
                {
                    st.dispatch(AppAction::Command(CommandId::PowerOn));
                }
            }
            LRESULT(0)
        }
        WM_RBUTTONDOWN => {
            if st.ctrl.is_captured() {
                st.dispatch(AppAction::MouseButton {
                    button: MouseButton::Right,
                    pressed: true,
                });
            }
            LRESULT(0)
        }
        WM_RBUTTONUP => {
            if st.ctrl.is_captured() {
                st.dispatch(AppAction::MouseButton {
                    button: MouseButton::Right,
                    pressed: false,
                });
                return LRESULT(0);
            }
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if let Some(hit) = st.layout.hit_test(x_dip, y_dip).cloned() {
                match hit.target {
                    HitTarget::SelectVm(slug) => {
                        st.dispatch(AppAction::SelectVm(slug));
                        let (px, py) = lparam_to_px(lparam);
                        let (sx, sy) = client_to_screen(hwnd, px, py);
                        let menu_cmds = [
                            Some(CommandId::PowerOn),
                            Some(CommandId::BootToOpenFirmware),
                            Some(CommandId::Pause),
                            Some(CommandId::Resume),
                            Some(CommandId::PowerOff),
                            None,
                            Some(CommandId::OpenVmSettings),
                            Some(CommandId::OpenSnapshots),
                            Some(CommandId::DuplicateMachine),
                            Some(CommandId::RevealMachineFolder),
                            None,
                            Some(CommandId::DeleteMachine),
                        ];
                        if let Some(cmd) = show_context_menu(hwnd, sx, sy, &menu_cmds, &st.ctrl) {
                            st.dispatch(AppAction::Command(cmd));
                        }
                    }
                    HitTarget::DockTab { side, panel } => {
                        let choices = vec![
                            "Dock Left".to_owned(),
                            "Dock Right".to_owned(),
                            "Dock Top".to_owned(),
                            "Dock Bottom".to_owned(),
                            "Float in Separate Window".to_owned(),
                            "Close Panel".to_owned(),
                        ];
                        let cur = match side {
                            DockSide::Left => Some(0),
                            DockSide::Right => Some(1),
                            DockSide::Top => Some(2),
                            DockSide::Bottom => Some(3),
                        };
                        let anchor = RectF::new(x_dip, y_dip, 1.0, 1.0);
                        if let Some(idx) =
                            show_popup_choices(hwnd, anchor, st.dpi_scale(), &choices, cur)
                        {
                            match idx {
                                0 => st.dispatch(AppAction::DockMovePanel {
                                    panel,
                                    target: DockDropTarget::DockSide(DockSide::Left),
                                }),
                                1 => st.dispatch(AppAction::DockMovePanel {
                                    panel,
                                    target: DockDropTarget::DockSide(DockSide::Right),
                                }),
                                2 => st.dispatch(AppAction::DockMovePanel {
                                    panel,
                                    target: DockDropTarget::DockSide(DockSide::Top),
                                }),
                                3 => st.dispatch(AppAction::DockMovePanel {
                                    panel,
                                    target: DockDropTarget::DockSide(DockSide::Bottom),
                                }),
                                4 => st.dispatch(AppAction::DockMovePanel {
                                    panel,
                                    target: DockDropTarget::Float,
                                }),
                                5 => st.dispatch(AppAction::DockClosePanel(panel)),
                                _ => {}
                            }
                        }
                    }
                    _ => {}
                }
            }
            LRESULT(0)
        }
        WM_MBUTTONDOWN | WM_MBUTTONUP => {
            if st.ctrl.is_captured() {
                st.dispatch(AppAction::MouseButton {
                    button: MouseButton::Middle,
                    pressed: msg == WM_MBUTTONDOWN,
                });
            }
            LRESULT(0)
        }
        WM_KEYDOWN | WM_SYSKEYDOWN | WM_KEYUP | WM_SYSKEYUP => {
            let pressed = matches!(msg, WM_KEYDOWN | WM_SYSKEYDOWN);
            if st.ctrl.is_captured() {
                let (scancode, extended, repeat) = decode_key_lparam(lparam);
                if !(pressed && repeat)
                    && let Some(key) = scancode_to_physical_key(scancode, extended)
                {
                    st.dispatch(AppAction::KeyEvent { key, pressed });
                }
                return LRESULT(0);
            }
            if msg == WM_KEYDOWN {
                let vk = (wparam.0 & 0xFFFF) as u16;
                // SAFETY: Queries modifier key state on the UI thread.
                let ctrl_down = unsafe { (GetKeyState(i32::from(VK_CONTROL.0)) & (1 << 15)) != 0 };
                if vk == VK_F11.0 {
                    st.dispatch(AppAction::Command(CommandId::ToggleFullscreen));
                    return LRESULT(0);
                }
                if ctrl_down && vk == b'N' as u16 {
                    st.dispatch(AppAction::Command(CommandId::NewMachine));
                    return LRESULT(0);
                }
                if ctrl_down && vk == VK_OEM_COMMA.0 {
                    st.dispatch(AppAction::Command(CommandId::OpenAppSettings));
                    return LRESULT(0);
                }
                if ctrl_down && vk == b'D' as u16 {
                    st.dispatch(AppAction::Command(CommandId::OpenVmSettings));
                    return LRESULT(0);
                }
            }
            // SAFETY: Unhandled key forwarded to default proc.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_APP_WINKEY => {
            if st.ctrl.is_captured() {
                let key = if wparam.0 != 0 {
                    PhysicalKey::RightSuper
                } else {
                    PhysicalKey::LeftSuper
                };
                let pressed = lparam.0 != 0;
                st.dispatch(AppAction::KeyEvent { key, pressed });
            }
            LRESULT(0)
        }
        WM_KILLFOCUS => {
            if st.pointer.dragging_dock_panel.is_some()
                || st.pointer.pending_dock_drag.is_some()
                || st.pointer.dragging_dock_splitter.is_some()
            {
                st.pointer.dragging_dock_panel = None;
                st.pointer.pending_dock_drag = None;
                st.pointer.dragging_dock_splitter = None;
                st.pointer.dock_drop_preview = None;
                st.sync_docked_controls();
                st.invalidate();
            }
            if st.ctrl.is_captured() {
                st.dispatch(AppAction::WindowFocusLost);
            }
            LRESULT(0)
        }
        WM_ACTIVATE => {
            if (wparam.0 & 0xFFFF) == 0 && st.ctrl.is_captured() {
                st.dispatch(AppAction::WindowFocusLost);
            }
            // SAFETY: Default activation handling.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_APP_TOOL_ACTION => {
            let pending: Vec<AppAction> = st.tool_queue.borrow_mut().drain(..).collect();
            for action in pending {
                st.dispatch(action);
            }
            LRESULT(0)
        }
        WM_APP_WAKE | WM_TIMER => {
            let (changed, effects) = st.ctrl.tick();
            st.run_effects(effects);
            let running = st.ctrl.running_count();
            if running != st.last_running_count {
                st.last_running_count = running;
                st.canvas.invalidate_png_cache();
            }
            let cur_seq = st.ctrl.selected_viewport().map_or(0, |v| v.latest_seq());
            let new_frame = cur_seq != st.last_painted_seq;
            if new_frame {
                st.last_painted_seq = cur_seq;
            }
            if changed || msg == WM_TIMER {
                st.tools.sync(&st.ctrl, st.palette);
            }
            if changed || new_frame {
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_CLOSE => {
            st.capture_guard.leave();
            st.tools.destroy_all();
            st.save_geometry();
            st.ctrl.shutdown();
            // SAFETY: Destroys main window, triggering `WM_DESTROY`.
            unsafe {
                let _ = DestroyWindow(hwnd);
            }
            LRESULT(0)
        }
        WM_DESTROY => {
            // SAFETY: Reclaims the boxed `MainWindowState` and posts quit.
            unsafe {
                SetWindowLongPtrW(hwnd, GWLP_USERDATA, 0);
                drop(Box::from_raw(state_ptr));
                PostQuitMessage(0);
            }
            LRESULT(0)
        }
        _ => {
            // SAFETY: Default Win32 message handling.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
    }
}

unsafe fn create_tooltip(parent: HWND) -> HWND {
    // SAFETY: Standard Win32 tooltip control attached to `parent` with `TTF_SUBCLASS`.
    unsafe {
        let Ok(tip) = CreateWindowExW(
            WS_EX_TOPMOST,
            TOOLTIPS_CLASSW,
            w!(""),
            WS_POPUP
                | windows::Win32::UI::WindowsAndMessaging::WINDOW_STYLE(
                    TTS_ALWAYSTIP | TTS_NOPREFIX,
                ),
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            Some(parent),
            None,
            None,
            None,
        ) else {
            return HWND::default();
        };
        let mut empty = [0u16; 1];
        let ti = TTTOOLINFOW {
            cbSize: std::mem::size_of::<TTTOOLINFOW>() as u32,
            uFlags: TTF_IDISHWND | TTF_SUBCLASS,
            hwnd: parent,
            uId: parent.0 as usize,
            lpszText: PWSTR(empty.as_mut_ptr()),
            ..Default::default()
        };
        let _ = SendMessageW(
            tip,
            TTM_ADDTOOLW,
            None,
            Some(LPARAM((&raw const ti) as isize)),
        );
        let _ = SendMessageW(tip, TTM_ACTIVATE, Some(WPARAM(0)), None);
        tip
    }
}

unsafe fn create_search_edit(parent: HWND) -> HWND {
    // SAFETY: Creates a standard borderless Win32 `EDIT` child control with placeholder cue banner.
    unsafe {
        let Ok(edit) = CreateWindowExW(
            Default::default(),
            w!("EDIT"),
            w!(""),
            WS_CHILD
                | WS_VISIBLE
                | WS_CLIPSIBLINGS
                | windows::Win32::UI::WindowsAndMessaging::WINDOW_STYLE(ES_AUTOHSCROLL as u32),
            0,
            0,
            100,
            20,
            Some(parent),
            Some(HMENU(ID_SEARCH_EDIT as *mut std::ffi::c_void)),
            None,
            None,
        ) else {
            return HWND::default();
        };
        let cue = to_wide("Search machines...");
        let _ = SendMessageW(
            edit,
            EM_SETCUEBANNER,
            Some(WPARAM(1)),
            Some(LPARAM(cue.as_ptr() as isize)),
        );
        edit
    }
}

fn read_window_text(hwnd: HWND) -> String {
    if hwnd.0.is_null() {
        return String::new();
    }
    // SAFETY: Reads UTF-16 text from the child `EDIT` control into a sized stack/heap buffer.
    unsafe {
        let len = GetWindowTextLengthW(hwnd);
        if len <= 0 {
            return String::new();
        }
        let mut buf = vec![0u16; (len as usize) + 1];
        let copied = GetWindowTextW(hwnd, &mut buf);
        String::from_utf16_lossy(&buf[..copied.max(0) as usize])
    }
}

fn lparam_to_px(lparam: LPARAM) -> (i32, i32) {
    let x = (lparam.0 & 0xFFFF) as i16 as i32;
    let y = ((lparam.0 >> 16) & 0xFFFF) as i16 as i32;
    (x, y)
}

fn lparam_to_dip(lparam: LPARAM, dpi_scale: f32) -> (f32, f32) {
    let (px, py) = lparam_to_px(lparam);
    ((px as f32) / dpi_scale, (py as f32) / dpi_scale)
}
