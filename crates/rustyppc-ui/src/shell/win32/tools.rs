//! Independent modeless Win32 tool windows: interactive Serial Console and Debug Trace viewer.
//!
//! Modeless windows never hold raw pointers to [`AppController`]: the main window pushes read-only
//! view snapshots into them via [`ToolWindows::sync`], and tool windows post [`AppAction`]s back
//! to the main window through [`ToolActionQueue`] + [`WM_APP_TOOL_ACTION`].

use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::sync::Once;

use rustyppc_debug::trace::{TraceFilter, TraceLevel, TraceSubsystem};
use rustyppc_ui::core::controller::{AppAction, AppController};
use rustyppc_ui::core::store::SerialBackendKind;
use windows::Win32::Foundation::{HWND, LPARAM, LRESULT, RECT, WPARAM};
use windows::Win32::Graphics::Gdi::{
    BeginPaint, CreateFontW, CreateSolidBrush, DeleteObject, EndPaint, FONT_CHARSET,
    FONT_CLIP_PRECISION, FONT_OUTPUT_PRECISION, FONT_QUALITY, FW_NORMAL, HBRUSH, HDC, HFONT,
    InvalidateRect, SetBkColor, SetTextColor,
};
use windows::Win32::System::LibraryLoader::GetModuleHandleW;
use windows::Win32::UI::Controls::WM_MOUSELEAVE;
use windows::Win32::UI::HiDpi::GetDpiForWindow;
use windows::Win32::UI::Input::KeyboardAndMouse::{
    GetKeyState, ReleaseCapture, SetCapture, SetFocus, TME_LEAVE, TRACKMOUSEEVENT, TrackMouseEvent,
    VK_CONTROL, VK_DELETE, VK_DOWN, VK_ESCAPE, VK_LEFT, VK_RIGHT, VK_SHIFT, VK_UP,
};
use windows::Win32::UI::WindowsAndMessaging::{
    CREATESTRUCTW, CS_HREDRAW, CS_VREDRAW, CallWindowProcW, CreateWindowExW, DefWindowProcW,
    DestroyWindow, ES_AUTOHSCROLL, ES_AUTOVSCROLL, ES_MULTILINE, ES_READONLY, GWLP_USERDATA,
    GWLP_WNDPROC, GetClientRect, GetParent, GetWindowLongPtrW, GetWindowRect, IDC_ARROW, IDC_HAND,
    IsIconic, IsWindow, LoadCursorW, MoveWindow, PostMessageW, RegisterClassExW, SW_RESTORE,
    SW_SHOWNORMAL, SWP_NOACTIVATE, SWP_NOZORDER, SendMessageW, SetCursor, SetForegroundWindow,
    SetWindowLongPtrW, SetWindowPos, SetWindowTextW, ShowWindow, WINDOW_EX_STYLE, WINDOW_STYLE,
    WM_APP, WM_CHAR, WM_CLOSE, WM_COPY, WM_CREATE, WM_CTLCOLORSTATIC, WM_DESTROY, WM_DPICHANGED,
    WM_ERASEBKGND, WM_KEYDOWN, WM_LBUTTONDOWN, WM_LBUTTONUP, WM_MOUSEMOVE, WM_PAINT, WM_PASTE,
    WM_PRINTCLIENT, WM_SETCURSOR, WM_SETFONT, WM_SIZE, WNDCLASSEXW, WNDPROC, WS_CHILD,
    WS_CLIPCHILDREN, WS_CLIPSIBLINGS, WS_HSCROLL, WS_OVERLAPPEDWINDOW, WS_VISIBLE, WS_VSCROLL,
};
use windows::core::{PCWSTR, w};

use crate::shell::win32::effects::{copy_to_clipboard, read_clipboard_text};
use crate::shell::win32::form_view::show_popup_choices;
use crate::shell::win32::gfx::{D2dCanvas, RectF, TextAlign, TextStyle};
use crate::shell::win32::menu::to_wide;
use crate::shell::win32::theme::{
    WinPalette, apply_control_dark_scrollbar, apply_titlebar_dark_mode,
};

/// Private Win32 message posted to the main window when a modeless tool enqueues an [`AppAction`].
pub const WM_APP_TOOL_ACTION: u32 = WM_APP + 3;

/// Single-threaded UI action queue shared between the main window and modeless tool windows.
pub type ToolActionQueue = Rc<RefCell<VecDeque<AppAction>>>;

const SERIAL_CLASS: PCWSTR = w!("RustyPPC.SerialConsole");
const TRACE_CLASS: PCWSTR = w!("RustyPPC.DebugTrace");
static REGISTER_ONCE: Once = Once::new();

const SERIAL_HEADER_H: f32 = 42.0;
const TRACE_HEADER_H: f32 = 42.0;
const TRACE_STRIP_H: f32 = 62.0;
const PAD: f32 = 12.0;

const EM_SETSEL: u32 = 0x00B1;
const EM_SETRECT: u32 = 0x00B3;
const EM_SCROLLCARET: u32 = 0x00B7;
const EM_SETLIMITTEXT: u32 = 0x00C5;

const TRACE_SUBSYSTEMS: [(TraceSubsystem, &str); 16] = [
    (TraceSubsystem::CPU, "CPU"),
    (TraceSubsystem::MMU, "MMU"),
    (TraceSubsystem::EXC, "EXC"),
    (TraceSubsystem::BRIDGE, "BRIDGE"),
    (TraceSubsystem::PCI, "PCI"),
    (TraceSubsystem::MACIO, "MACIO"),
    (TraceSubsystem::DBDMA, "DBDMA"),
    (TraceSubsystem::PMU, "PMU"),
    (TraceSubsystem::SERIAL, "SERIAL"),
    (TraceSubsystem::STORAGE, "STORAGE"),
    (TraceSubsystem::VIDEO, "VIDEO"),
    (TraceSubsystem::AUDIO, "AUDIO"),
    (TraceSubsystem::NET, "NET"),
    (TraceSubsystem::IRQ, "IRQ"),
    (TraceSubsystem::MACHINE, "MACHINE"),
    (TraceSubsystem::VMM, "VMM"),
];

const TRACE_LEVELS: [(TraceLevel, &str); 5] = [
    (TraceLevel::Error, "Error"),
    (TraceLevel::Warn, "Warn"),
    (TraceLevel::Info, "Info"),
    (TraceLevel::Debug, "Debug"),
    (TraceLevel::Trace, "Trace"),
];

fn post_tool_action(owner: HWND, queue: &ToolActionQueue, action: AppAction) {
    queue.borrow_mut().push_back(action);
    // SAFETY: `owner` is the main window HWND on the same UI thread.
    unsafe {
        let _ = PostMessageW(Some(owner), WM_APP_TOOL_ACTION, WPARAM(0), LPARAM(0));
    }
}

/// Manages single-instance modeless tool windows owned logically by the main window.
pub struct ToolWindows {
    owner: HWND,
    queue: ToolActionQueue,
    serial_hwnd: Option<HWND>,
    trace_hwnd: Option<HWND>,
}

impl ToolWindows {
    pub fn new(owner: HWND, queue: ToolActionQueue) -> Self {
        register_tool_classes();
        Self {
            owner,
            queue,
            serial_hwnd: None,
            trace_hwnd: None,
        }
    }

    pub fn open_serial(&mut self, ctrl: &AppController, palette: WinPalette) {
        self.prune_closed();
        if let Some(hwnd) = self.serial_hwnd {
            bring_to_front(hwnd);
            self.sync_serial(hwnd, ctrl, palette);
            return;
        }
        let vm = SerialSnapshot::from_controller(ctrl);
        if let Some(hwnd) = create_serial_window(self.owner, Rc::clone(&self.queue), palette, &vm) {
            self.serial_hwnd = Some(hwnd);
            self.sync_serial(hwnd, ctrl, palette);
        }
    }

    pub fn open_trace(&mut self, ctrl: &AppController, palette: WinPalette) {
        self.prune_closed();
        if let Some(hwnd) = self.trace_hwnd {
            bring_to_front(hwnd);
            self.sync_trace(hwnd, ctrl, palette);
            return;
        }
        let vm = TraceSnapshot::from_controller(ctrl);
        if let Some(hwnd) = create_trace_window(self.owner, Rc::clone(&self.queue), palette, &vm) {
            self.trace_hwnd = Some(hwnd);
            self.sync_trace(hwnd, ctrl, palette);
        }
    }

    /// Pushes current controller state and palette to all open modeless tool windows.
    pub fn sync(&mut self, ctrl: &AppController, palette: WinPalette) {
        self.prune_closed();
        if let Some(hwnd) = self.serial_hwnd {
            self.sync_serial(hwnd, ctrl, palette);
        }
        if let Some(hwnd) = self.trace_hwnd {
            self.sync_trace(hwnd, ctrl, palette);
        }
    }

    /// Destroys all open modeless tool windows when the main window is closing.
    pub fn destroy_all(&mut self) {
        for slot in [&mut self.serial_hwnd, &mut self.trace_hwnd] {
            if let Some(hwnd) = slot.take() {
                // SAFETY: Checks liveness before destroying modeless window.
                unsafe {
                    if IsWindow(Some(hwnd)).as_bool() {
                        let _ = DestroyWindow(hwnd);
                    }
                }
            }
        }
    }

    fn prune_closed(&mut self) {
        for slot in [&mut self.serial_hwnd, &mut self.trace_hwnd] {
            if let Some(hwnd) = *slot {
                // SAFETY: Queries whether the modeless window still exists.
                if !unsafe { IsWindow(Some(hwnd)).as_bool() } {
                    *slot = None;
                }
            }
        }
    }

    fn sync_serial(&self, hwnd: HWND, ctrl: &AppController, palette: WinPalette) {
        let snap = SerialSnapshot::from_controller(ctrl);
        // SAFETY: `hwnd` is a verified live `RustyPPC.SerialConsole` window on this UI thread.
        let ptr = unsafe { GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut SerialWindowState };
        if ptr.is_null() {
            return;
        }
        // SAFETY: Single-threaded UI update; no re-entrant access to `SerialWindowState`.
        let st = unsafe { &mut *ptr };
        st.apply_snapshot(&snap, palette);
    }

    fn sync_trace(&self, hwnd: HWND, ctrl: &AppController, palette: WinPalette) {
        let snap = TraceSnapshot::from_controller(ctrl);
        // SAFETY: `hwnd` is a verified live `RustyPPC.DebugTrace` window on this UI thread.
        let ptr = unsafe { GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut TraceWindowState };
        if ptr.is_null() {
            return;
        }
        // SAFETY: Single-threaded UI update; no re-entrant access to `TraceWindowState`.
        let st = unsafe { &mut *ptr };
        st.apply_snapshot(&snap, palette);
    }
}

fn bring_to_front(hwnd: HWND) {
    // SAFETY: Restores minimized tool window and brings it to foreground.
    unsafe {
        if IsIconic(hwnd).as_bool() {
            let _ = ShowWindow(hwnd, SW_RESTORE);
        }
        let _ = SetForegroundWindow(hwnd);
    }
}

fn register_tool_classes() {
    REGISTER_ONCE.call_once(|| {
        // SAFETY: Registers Serial Console and Debug Trace window classes once per process.
        unsafe {
            let Ok(hinstance) = GetModuleHandleW(None) else {
                return;
            };
            let cursor = LoadCursorW(None, IDC_ARROW).unwrap_or_default();
            let serial_wc = WNDCLASSEXW {
                cbSize: std::mem::size_of::<WNDCLASSEXW>() as u32,
                style: CS_HREDRAW | CS_VREDRAW,
                lpfnWndProc: Some(serial_wnd_proc),
                hInstance: hinstance.into(),
                hCursor: cursor,
                lpszClassName: SERIAL_CLASS,
                ..Default::default()
            };
            let _ = RegisterClassExW(&raw const serial_wc);

            let trace_wc = WNDCLASSEXW {
                cbSize: std::mem::size_of::<WNDCLASSEXW>() as u32,
                style: CS_HREDRAW | CS_VREDRAW,
                lpfnWndProc: Some(trace_wnd_proc),
                hInstance: hinstance.into(),
                hCursor: cursor,
                lpszClassName: TRACE_CLASS,
                ..Default::default()
            };
            let _ = RegisterClassExW(&raw const trace_wc);
        }
    });
}

// ═════════════════════════════════════════════════════════════════════════════
// Serial Console (Real-Time Interactive SCC Channel A Terminal)
// ═════════════════════════════════════════════════════════════════════════════

struct SerialSnapshot {
    slug: String,
    title: String,
    status_text: String,
    connected: bool,
    can_send: bool,
    tx_seq: u64,
    text: String,
}

impl SerialSnapshot {
    fn from_controller(ctrl: &AppController) -> Self {
        let Some(profile) = ctrl.selected_profile() else {
            return Self {
                slug: String::new(),
                title: "Serial Console".to_owned(),
                status_text: "No Machine Selected".to_owned(),
                connected: false,
                can_send: false,
                tx_seq: 0,
                text: String::new(),
            };
        };

        let title = format!("Serial Console — {}", profile.vm.name);
        let live = ctrl.selected_live();
        let (status_text, connected, can_send, tx_seq, text) =
            match profile.devices.serial_a.backend {
                SerialBackendKind::Console => {
                    if let Some(vm) = live
                        && let Some(ref handle) = vm.serial_console
                    {
                        (
                            "SCC Channel A · Connected".to_owned(),
                            true,
                            true,
                            handle.tx_seq(),
                            vm.serial_text_cache.clone(),
                        )
                    } else {
                        (
                            "SCC Channel A · Powered Off".to_owned(),
                            false,
                            false,
                            0,
                            String::new(),
                        )
                    }
                }
                SerialBackendKind::Tcp => (
                    format!(
                        "SCC Channel A · TCP 127.0.0.1:{}",
                        profile.devices.serial_a.tcp_port
                    ),
                    false,
                    false,
                    0,
                    String::new(),
                ),
                SerialBackendKind::File => (
                    "SCC Channel A · File Log".to_owned(),
                    false,
                    false,
                    0,
                    String::new(),
                ),
                SerialBackendKind::None => (
                    "SCC Channel A · Disabled".to_owned(),
                    false,
                    false,
                    0,
                    String::new(),
                ),
            };

        Self {
            slug: profile.slug.clone(),
            title,
            status_text,
            connected,
            can_send,
            tx_seq,
            text,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SerialTarget {
    Copy,
    Clear,
}

#[derive(Debug, Clone, Copy)]
struct SerialHit {
    rect: RectF,
    target: SerialTarget,
    enabled: bool,
}

struct SerialCreatePayload {
    owner: HWND,
    queue: ToolActionQueue,
    palette: WinPalette,
}

struct SerialWindowState {
    hwnd: HWND,
    owner: HWND,
    queue: ToolActionQueue,
    palette: WinPalette,
    canvas: D2dCanvas,
    edit: HWND,
    orig_edit_proc: isize,
    mono_font: HFONT,
    edit_bg_brush: HBRUSH,
    title: String,
    slug: String,
    status_text: String,
    connected: bool,
    can_send: bool,
    last_seq: u64,
    raw_text: String,
    hits: Vec<SerialHit>,
    hovered: Option<SerialTarget>,
    pressed: Option<SerialTarget>,
    mouse_x: f32,
    mouse_y: f32,
    tracking_mouse: bool,
}

impl SerialWindowState {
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
        // SAFETY: Requests repaint of header bar.
        unsafe {
            let _ = InvalidateRect(Some(self.hwnd), None, false);
        }
    }

    fn rebuild_theme_and_font(&mut self, dpi: f32) {
        if !self.mono_font.0.is_null() {
            // SAFETY: Releases prior GDI font.
            unsafe {
                let _ = DeleteObject(self.mono_font.into());
            }
        }
        self.mono_font = create_mono_font(dpi, 13.0);
        // SAFETY: Applies monospace ClearType font to child terminal `EDIT`.
        unsafe {
            let _ = SendMessageW(
                self.edit,
                WM_SETFONT,
                Some(WPARAM(self.mono_font.0 as usize)),
                Some(LPARAM(1)),
            );
        }
        self.rebuild_brush();
    }

    fn rebuild_brush(&mut self) {
        if !self.edit_bg_brush.0.is_null() {
            // SAFETY: Releases prior GDI background brush.
            unsafe {
                let _ = DeleteObject(self.edit_bg_brush.into());
            }
        }
        // SAFETY: Creates solid brush matching terminal surface.
        self.edit_bg_brush = unsafe { CreateSolidBrush(self.palette.bg_input.colorref()) };
        apply_control_dark_scrollbar(self.edit, self.palette.is_dark);
        // SAFETY: Forces child `EDIT` to repaint with updated colors.
        unsafe {
            let _ = InvalidateRect(Some(self.edit), None, true);
        }
    }

    fn layout_edit(&self) {
        let (w_px, h_px) = self.client_size_px();
        let top_px = (SERIAL_HEADER_H * self.dpi_scale()).round() as i32;
        let pad_px = (6.0 * self.dpi_scale()).round() as i32;
        let ew = (w_px as i32 - pad_px * 2).max(1);
        let eh = (h_px as i32 - top_px - pad_px * 2).max(1);
        // SAFETY: Repositions child terminal `EDIT` below the header bar and resets its wrap rect.
        unsafe {
            let _ = MoveWindow(self.edit, pad_px, top_px + pad_px, ew, eh, true);
            let _ = SendMessageW(self.edit, EM_SETRECT, Some(WPARAM(0)), Some(LPARAM(0)));
        }
    }

    fn apply_snapshot(&mut self, snap: &SerialSnapshot, palette: WinPalette) {
        let mut dirty = false;
        if self.palette.is_dark != palette.is_dark
            || self.palette.accent != palette.accent
            || self.palette.bg_input != palette.bg_input
        {
            self.palette = palette;
            apply_titlebar_dark_mode(self.hwnd, palette.is_dark);
            self.rebuild_brush();
            dirty = true;
        }
        if self.title != snap.title {
            self.title = snap.title.clone();
            let wide = to_wide(&self.title);
            // SAFETY: Updates modeless window title.
            unsafe {
                let _ = SetWindowTextW(self.hwnd, PCWSTR(wide.as_ptr()));
            }
        }
        if self.status_text != snap.status_text
            || self.connected != snap.connected
            || self.can_send != snap.can_send
        {
            self.status_text = snap.status_text.clone();
            self.connected = snap.connected;
            self.can_send = snap.can_send;
            dirty = true;
        }
        if self.slug != snap.slug || self.last_seq != snap.tx_seq || self.raw_text != snap.text {
            self.slug = snap.slug.clone();
            self.last_seq = snap.tx_seq;
            self.raw_text = snap.text.clone();
            set_edit_text_crlf(self.edit, &self.raw_text, true);
            dirty = true;
        }
        if dirty {
            self.invalidate();
        }
    }

    fn hit_test(&self, x: f32, y: f32) -> Option<SerialHit> {
        self.hits
            .iter()
            .rev()
            .find(|h| h.rect.contains(x, y))
            .copied()
    }

    fn paint(&mut self, hdc: HDC) {
        let (w_px, h_px) = self.client_size_px();
        if w_px == 0 || h_px == 0 {
            return;
        }
        let scale = self.dpi_scale();
        let w_dip = (w_px as f32) / scale;
        let palette = self.palette;

        if !self.canvas.begin_draw(hdc, w_px, h_px, palette.bg_input) {
            return;
        }
        self.hits.clear();

        let header = RectF::new(0.0, 0.0, w_dip, SERIAL_HEADER_H);
        self.canvas.fill_rect(header, palette.bg_sidebar.d2d());
        self.canvas.draw_line(
            0.0,
            SERIAL_HEADER_H,
            w_dip,
            SERIAL_HEADER_H,
            1.0,
            palette.border.d2d(),
        );

        let dot_col = if self.connected {
            palette.running
        } else {
            palette.stopped
        };
        self.canvas
            .fill_circle(PAD + 5.0, SERIAL_HEADER_H * 0.5, 4.0, dot_col.d2d());
        self.canvas.draw_text(
            &self.status_text,
            RectF::new(PAD + 16.0, 0.0, (w_dip - 170.0).max(100.0), SERIAL_HEADER_H),
            TextStyle::Body,
            TextAlign::Left,
            true,
            palette.text_primary.d2d(),
        );

        let btn_y = (SERIAL_HEADER_H - 26.0) * 0.5;
        let clear_rect = RectF::new(w_dip - PAD - 64.0, btn_y, 64.0, 26.0);
        let copy_rect = RectF::new(clear_rect.x - 72.0, btn_y, 64.0, 26.0);
        self.draw_header_btn(
            copy_rect,
            "Copy",
            SerialTarget::Copy,
            !self.raw_text.is_empty(),
        );
        self.draw_header_btn(
            clear_rect,
            "Clear",
            SerialTarget::Clear,
            self.can_send && !self.raw_text.is_empty(),
        );

        self.canvas.end_draw();
    }

    fn draw_header_btn(&mut self, rect: RectF, label: &str, target: SerialTarget, enabled: bool) {
        let palette = self.palette;
        let hovered = enabled && self.hovered == Some(target);
        let pressed = enabled && self.pressed == Some(target);
        let fill = if !enabled {
            palette.bg_sidebar
        } else if pressed {
            palette.bg_pressed
        } else if hovered {
            palette.bg_hover
        } else {
            palette.bg_control
        };
        let text_col = if enabled {
            palette.text_primary
        } else {
            palette.text_muted
        };
        self.canvas.fill_rounded_rect(rect, 4.0, fill.d2d());
        self.canvas
            .stroke_rounded_rect(rect, 4.0, 1.0, palette.border.d2d());
        self.canvas.draw_text(
            label,
            rect,
            TextStyle::Caption,
            TextAlign::Center,
            true,
            text_col.d2d(),
        );
        self.hits.push(SerialHit {
            rect,
            target,
            enabled,
        });
    }
}

impl Drop for SerialWindowState {
    fn drop(&mut self) {
        // SAFETY: Releases GDI font and brush owned by the Serial Console window.
        unsafe {
            if !self.mono_font.0.is_null() {
                let _ = DeleteObject(self.mono_font.into());
            }
            if !self.edit_bg_brush.0.is_null() {
                let _ = DeleteObject(self.edit_bg_brush.into());
            }
        }
    }
}

fn create_serial_window(
    owner: HWND,
    queue: ToolActionQueue,
    palette: WinPalette,
    snap: &SerialSnapshot,
) -> Option<HWND> {
    // SAFETY: Creates independent modeless Serial Console window positioned near `owner`.
    unsafe {
        let hinstance = GetModuleHandleW(None).ok()?;
        let dpi = GetDpiForWindow(owner).max(96) as f32;
        let scale = dpi / 96.0;
        let w = (740.0 * scale).round() as i32;
        let h = (460.0 * scale).round() as i32;
        let mut owner_rc = RECT::default();
        let _ = GetWindowRect(owner, &raw mut owner_rc);
        let x = owner_rc.left + 48;
        let y = owner_rc.top + 48;

        let mut payload = SerialCreatePayload {
            owner,
            queue,
            palette,
        };
        let title_w = to_wide(&snap.title);
        let hwnd = CreateWindowExW(
            Default::default(),
            SERIAL_CLASS,
            PCWSTR(title_w.as_ptr()),
            WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
            x.max(20),
            y.max(20),
            w,
            h,
            None,
            None,
            Some(hinstance.into()),
            Some((&raw mut payload).cast()),
        )
        .ok()?;
        apply_titlebar_dark_mode(hwnd, palette.is_dark);
        let _ = ShowWindow(hwnd, SW_SHOWNORMAL);
        Some(hwnd)
    }
}

unsafe extern "system" fn serial_wnd_proc(
    hwnd: HWND,
    msg: u32,
    wparam: WPARAM,
    lparam: LPARAM,
) -> LRESULT {
    if msg == WM_CREATE {
        // SAFETY: `lparam` points to `CREATESTRUCTW` holding our `SerialCreatePayload`.
        unsafe {
            let cs = &*(lparam.0 as *const CREATESTRUCTW);
            let payload = &*(cs.lpCreateParams as *const SerialCreatePayload);
            let dpi = GetDpiForWindow(hwnd).max(96) as f32;
            let Ok(canvas) = D2dCanvas::new(hwnd, dpi) else {
                return LRESULT(-1);
            };
            let edit = create_readonly_multiline_edit(hwnd, false);
            let orig_edit_proc =
                SetWindowLongPtrW(edit, GWLP_WNDPROC, serial_edit_proc as *const () as isize);
            let mut state = Box::new(SerialWindowState {
                hwnd,
                owner: payload.owner,
                queue: Rc::clone(&payload.queue),
                palette: payload.palette,
                canvas,
                edit,
                orig_edit_proc,
                mono_font: HFONT::default(),
                edit_bg_brush: HBRUSH::default(),
                title: String::new(),
                slug: String::new(),
                status_text: String::new(),
                connected: false,
                can_send: false,
                last_seq: u64::MAX,
                raw_text: String::new(),
                hits: Vec::new(),
                hovered: None,
                pressed: None,
                mouse_x: 0.0,
                mouse_y: 0.0,
                tracking_mouse: false,
            });
            state.rebuild_theme_and_font(dpi);
            state.layout_edit();
            SetWindowLongPtrW(hwnd, GWLP_USERDATA, Box::into_raw(state) as isize);
            let _ = SetFocus(Some(edit));
        }
        return LRESULT(0);
    }

    // SAFETY: Retrieves live `SerialWindowState` stored in `GWLP_USERDATA`.
    let ptr = unsafe { GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut SerialWindowState };
    if ptr.is_null() {
        // SAFETY: Default window proc before `WM_CREATE` or after `WM_DESTROY`.
        return unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) };
    }
    // SAFETY: Valid single-threaded state alive until `WM_DESTROY`.
    let st = unsafe { &mut *ptr };

    match msg {
        WM_ERASEBKGND => LRESULT(1),
        WM_PAINT => {
            // SAFETY: Brackets Direct2D rendering with `BeginPaint`/`EndPaint`.
            unsafe {
                let mut ps = Default::default();
                let hdc = BeginPaint(hwnd, &raw mut ps);
                st.paint(hdc);
                let _ = EndPaint(hwnd, &raw const ps);
            }
            LRESULT(0)
        }
        WM_PRINTCLIENT => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            st.paint(hdc);
            LRESULT(0)
        }
        WM_SIZE => {
            st.layout_edit();
            st.invalidate();
            LRESULT(0)
        }
        WM_DPICHANGED => {
            let new_dpi = (wparam.0 & 0xFFFF) as f32;
            st.canvas.set_dpi(new_dpi);
            st.rebuild_theme_and_font(new_dpi);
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
            st.layout_edit();
            st.invalidate();
            LRESULT(0)
        }
        WM_CTLCOLORSTATIC => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            // SAFETY: Applies Fluent terminal foreground and background to read-only `EDIT`.
            unsafe {
                SetTextColor(hdc, st.palette.text_primary.colorref());
                SetBkColor(hdc, st.palette.bg_input.colorref());
            }
            LRESULT(st.edit_bg_brush.0 as isize)
        }
        WM_MOUSEMOVE => {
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
            st.mouse_x = x_dip;
            st.mouse_y = y_dip;
            let next = st.hit_test(x_dip, y_dip).map(|h| h.target);
            if next != st.hovered {
                st.hovered = next;
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_MOUSELEAVE => {
            st.tracking_mouse = false;
            if st.hovered.is_some() {
                st.hovered = None;
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_SETCURSOR => {
            if (lparam.0 & 0xFFFF) == 1 {
                let hand = st
                    .hit_test(st.mouse_x, st.mouse_y)
                    .is_some_and(|h| h.enabled);
                let id = if hand { IDC_HAND } else { IDC_ARROW };
                // SAFETY: Sets standard system cursor.
                unsafe {
                    if let Ok(cur) = LoadCursorW(None, id) {
                        SetCursor(Some(cur));
                        return LRESULT(1);
                    }
                }
            }
            // SAFETY: Default non-client cursor.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_LBUTTONDOWN => {
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if let Some(hit) = st.hit_test(x_dip, y_dip)
                && hit.enabled
            {
                st.pressed = Some(hit.target);
                // SAFETY: Pairs with `ReleaseCapture` on `WM_LBUTTONUP`.
                unsafe {
                    let _ = SetCapture(hwnd);
                }
                st.invalidate();
            } else {
                // SAFETY: Clicking terminal chrome returns focus to the terminal input area.
                unsafe {
                    let _ = SetFocus(Some(st.edit));
                }
            }
            LRESULT(0)
        }
        WM_LBUTTONUP => {
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if let Some(pressed) = st.pressed.take() {
                // SAFETY: Releases button pointer capture.
                unsafe {
                    let _ = ReleaseCapture();
                }
                if let Some(hit) = st.hit_test(x_dip, y_dip)
                    && hit.enabled
                    && hit.target == pressed
                {
                    match hit.target {
                        SerialTarget::Copy => copy_to_clipboard(hwnd, &st.raw_text),
                        SerialTarget::Clear => {
                            post_tool_action(st.owner, &st.queue, AppAction::SerialClear);
                        }
                    }
                }
                st.invalidate();
                // SAFETY: Keeps keyboard focus in the interactive terminal after button clicks.
                unsafe {
                    let _ = SetFocus(Some(st.edit));
                }
            }
            LRESULT(0)
        }
        WM_CLOSE => {
            // SAFETY: Destroys modeless Serial Console window.
            unsafe {
                let _ = DestroyWindow(hwnd);
            }
            LRESULT(0)
        }
        WM_DESTROY => {
            // SAFETY: Restores original `EDIT` proc and reclaims boxed `SerialWindowState`.
            unsafe {
                if st.orig_edit_proc != 0 {
                    let _ = SetWindowLongPtrW(st.edit, GWLP_WNDPROC, st.orig_edit_proc);
                }
                SetWindowLongPtrW(hwnd, GWLP_USERDATA, 0);
                drop(Box::from_raw(ptr));
            }
            LRESULT(0)
        }
        _ => {
            // SAFETY: Default window proc.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
    }
}

/// Subclass procedure for the Serial Console read-only `EDIT` turning it into a real-time terminal.
unsafe extern "system" fn serial_edit_proc(
    hwnd: HWND,
    msg: u32,
    wparam: WPARAM,
    lparam: LPARAM,
) -> LRESULT {
    // SAFETY: Queries parent `SerialWindowState` on the UI thread.
    let parent = unsafe { GetParent(hwnd).unwrap_or_default() };
    let ptr = unsafe { GetWindowLongPtrW(parent, GWLP_USERDATA) as *const SerialWindowState };
    if ptr.is_null() {
        // SAFETY: Fallback when parent state is already torn down.
        return unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) };
    }
    // SAFETY: Shared read-only borrow; `SerialWindowState` lives until `WM_DESTROY`.
    let st = unsafe { &*ptr };
    let orig = st.orig_edit_proc;

    match msg {
        WM_KEYDOWN => {
            let vk = (wparam.0 & 0xFFFF) as u16;
            // SAFETY: Queries modifier keys on the UI thread.
            let ctrl_down = unsafe { (GetKeyState(i32::from(VK_CONTROL.0)) & (1 << 15)) != 0 };
            let shift_down = unsafe { (GetKeyState(i32::from(VK_SHIFT.0)) & (1 << 15)) != 0 };
            if ctrl_down && shift_down && vk == b'C' as u16 {
                // SAFETY: Copies current selection from the terminal `EDIT`.
                unsafe {
                    let _ = SendMessageW(hwnd, WM_COPY, None, None);
                }
                return LRESULT(0);
            }
            if ctrl_down && vk == b'V' as u16 {
                if st.can_send {
                    send_clipboard_to_serial(hwnd, st.owner, &st.queue);
                }
                return LRESULT(0);
            }
            if st.can_send {
                let seq: Option<&[u8]> = match vk {
                    x if x == VK_UP.0 => Some(b"\x1b[A"),
                    x if x == VK_DOWN.0 => Some(b"\x1b[B"),
                    x if x == VK_RIGHT.0 => Some(b"\x1b[C"),
                    x if x == VK_LEFT.0 => Some(b"\x1b[D"),
                    x if x == VK_DELETE.0 => Some(b"\x7f"),
                    x if x == VK_ESCAPE.0 => Some(b"\x1b"),
                    _ => None,
                };
                if let Some(bytes) = seq {
                    post_tool_action(
                        st.owner,
                        &st.queue,
                        AppAction::SerialSendBytes(bytes.to_vec()),
                    );
                    return LRESULT(0);
                }
            }
        }
        WM_CHAR => {
            let ch = (wparam.0 & 0xFFFF) as u32;
            // Skip Ctrl+V (handled in WM_KEYDOWN) and suppress default read-only EDIT beep.
            if ch != 0x16
                && st.can_send
                && (ch == 0x0D
                    || ch == 0x08
                    || ch == 0x09
                    || (0x01..=0x1A).contains(&ch)
                    || (0x20..=0x7E).contains(&ch))
            {
                post_tool_action(
                    st.owner,
                    &st.queue,
                    AppAction::SerialSendBytes(vec![ch as u8]),
                );
            }
            return LRESULT(0);
        }
        WM_PASTE => {
            if st.can_send {
                send_clipboard_to_serial(hwnd, st.owner, &st.queue);
            }
            return LRESULT(0);
        }
        _ => {}
    }

    call_orig_wnd_proc(orig, hwnd, msg, wparam, lparam)
}

fn send_clipboard_to_serial(hwnd: HWND, owner: HWND, queue: &ToolActionQueue) {
    let Some(text) = read_clipboard_text(hwnd) else {
        return;
    };
    let mut bytes = Vec::with_capacity(text.len());
    let mut prev_cr = false;
    for b in text.bytes() {
        match b {
            b'\r' => {
                bytes.push(b'\r');
                prev_cr = true;
            }
            b'\n' => {
                if !prev_cr {
                    bytes.push(b'\r');
                }
                prev_cr = false;
            }
            0x08 | 0x09 | 0x20..=0x7E => {
                bytes.push(b);
                prev_cr = false;
            }
            _ => {
                prev_cr = false;
            }
        }
    }
    if !bytes.is_empty() {
        post_tool_action(owner, queue, AppAction::SerialSendBytes(bytes));
    }
}

fn call_orig_wnd_proc(
    orig: isize,
    hwnd: HWND,
    msg: u32,
    wparam: WPARAM,
    lparam: LPARAM,
) -> LRESULT {
    if orig == 0 {
        // SAFETY: Default proc fallback.
        return unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) };
    }
    // SAFETY: `orig` was returned by `SetWindowLongPtrW(edit, GWLP_WNDPROC, ...)` for this `EDIT`.
    unsafe {
        let proc: WNDPROC = std::mem::transmute(orig);
        CallWindowProcW(proc, hwnd, msg, wparam, lparam)
    }
}

// ═════════════════════════════════════════════════════════════════════════════
// Debug Trace Viewer (16-Subsystem Filter + Level + Export)
// ═════════════════════════════════════════════════════════════════════════════

struct TraceSnapshot {
    slug: String,
    title: String,
    is_live: bool,
    filter: TraceFilter,
    text: String,
}

impl TraceSnapshot {
    fn from_controller(ctrl: &AppController) -> Self {
        let Some(profile) = ctrl.selected_profile() else {
            return Self {
                slug: String::new(),
                title: "Debug Trace".to_owned(),
                is_live: false,
                filter: TraceFilter::default(),
                text: String::new(),
            };
        };
        let title = format!("Debug Trace — {}", profile.vm.name);
        if let Some(vm) = ctrl.selected_live() {
            Self {
                slug: profile.slug.clone(),
                title,
                is_live: true,
                filter: vm.trace_filter,
                text: vm.trace_text.clone(),
            }
        } else {
            Self {
                slug: profile.slug.clone(),
                title,
                is_live: false,
                filter: TraceFilter::default(),
                text: String::new(),
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TraceTarget {
    Refresh,
    Clear,
    Export,
    Copy,
    LevelDropdown,
    AllSubsystems,
    NoSubsystems,
    ToggleSubsystem(usize),
}

#[derive(Debug, Clone, Copy)]
struct TraceHit {
    rect: RectF,
    target: TraceTarget,
    enabled: bool,
}

struct TraceCreatePayload {
    owner: HWND,
    queue: ToolActionQueue,
    palette: WinPalette,
}

struct TraceWindowState {
    hwnd: HWND,
    owner: HWND,
    queue: ToolActionQueue,
    palette: WinPalette,
    canvas: D2dCanvas,
    edit: HWND,
    mono_font: HFONT,
    edit_bg_brush: HBRUSH,
    title: String,
    slug: String,
    is_live: bool,
    filter: TraceFilter,
    raw_text: String,
    hits: Vec<TraceHit>,
    hovered: Option<TraceTarget>,
    pressed: Option<TraceTarget>,
    mouse_x: f32,
    mouse_y: f32,
    tracking_mouse: bool,
}

impl TraceWindowState {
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
        // SAFETY: Requests repaint of Debug Trace chrome.
        unsafe {
            let _ = InvalidateRect(Some(self.hwnd), None, false);
        }
    }

    fn rebuild_theme_and_font(&mut self, dpi: f32) {
        if !self.mono_font.0.is_null() {
            // SAFETY: Releases prior GDI font.
            unsafe {
                let _ = DeleteObject(self.mono_font.into());
            }
        }
        self.mono_font = create_mono_font(dpi, 12.5);
        // SAFETY: Applies monospace ClearType font to child trace `EDIT`.
        unsafe {
            let _ = SendMessageW(
                self.edit,
                WM_SETFONT,
                Some(WPARAM(self.mono_font.0 as usize)),
                Some(LPARAM(1)),
            );
        }
        self.rebuild_brush();
    }

    fn rebuild_brush(&mut self) {
        if !self.edit_bg_brush.0.is_null() {
            // SAFETY: Releases prior GDI brush.
            unsafe {
                let _ = DeleteObject(self.edit_bg_brush.into());
            }
        }
        // SAFETY: Creates solid brush matching trace log surface.
        self.edit_bg_brush = unsafe { CreateSolidBrush(self.palette.bg_input.colorref()) };
        apply_control_dark_scrollbar(self.edit, self.palette.is_dark);
        // SAFETY: Repaints child `EDIT` with updated colors.
        unsafe {
            let _ = InvalidateRect(Some(self.edit), None, true);
        }
    }

    fn layout_edit(&self) {
        let (w_px, h_px) = self.client_size_px();
        let top_px = ((TRACE_HEADER_H + TRACE_STRIP_H) * self.dpi_scale()).round() as i32;
        let pad_px = (6.0 * self.dpi_scale()).round() as i32;
        let ew = (w_px as i32 - pad_px * 2).max(1);
        let eh = (h_px as i32 - top_px - pad_px * 2).max(1);
        // SAFETY: Positions child trace `EDIT` below the filter strip.
        unsafe {
            let _ = MoveWindow(self.edit, pad_px, top_px + pad_px, ew, eh, true);
        }
    }

    fn apply_snapshot(&mut self, snap: &TraceSnapshot, palette: WinPalette) {
        let mut dirty = false;
        if self.palette.is_dark != palette.is_dark
            || self.palette.accent != palette.accent
            || self.palette.bg_input != palette.bg_input
        {
            self.palette = palette;
            apply_titlebar_dark_mode(self.hwnd, palette.is_dark);
            self.rebuild_brush();
            dirty = true;
        }
        if self.title != snap.title {
            self.title = snap.title.clone();
            let wide = to_wide(&self.title);
            // SAFETY: Updates modeless Debug Trace title.
            unsafe {
                let _ = SetWindowTextW(self.hwnd, PCWSTR(wide.as_ptr()));
            }
        }
        if self.is_live != snap.is_live || self.filter != snap.filter {
            self.is_live = snap.is_live;
            self.filter = snap.filter;
            dirty = true;
        }
        if self.slug != snap.slug || self.raw_text != snap.text {
            self.slug = snap.slug.clone();
            self.raw_text = snap.text.clone();
            set_edit_text_crlf(self.edit, &self.raw_text, false);
            dirty = true;
        }
        if dirty {
            self.invalidate();
        }
    }

    fn hit_test(&self, x: f32, y: f32) -> Option<TraceHit> {
        self.hits
            .iter()
            .rev()
            .find(|h| h.rect.contains(x, y))
            .copied()
    }

    fn paint(&mut self, hdc: HDC) {
        let (w_px, h_px) = self.client_size_px();
        if w_px == 0 || h_px == 0 {
            return;
        }
        let scale = self.dpi_scale();
        let w_dip = (w_px as f32) / scale;
        let palette = self.palette;

        if !self.canvas.begin_draw(hdc, w_px, h_px, palette.bg_input) {
            return;
        }
        self.hits.clear();

        // ── Top Action Bar ──
        let header = RectF::new(0.0, 0.0, w_dip, TRACE_HEADER_H);
        self.canvas.fill_rect(header, palette.bg_sidebar.d2d());
        self.canvas.draw_line(
            0.0,
            TRACE_HEADER_H,
            w_dip,
            TRACE_HEADER_H,
            1.0,
            palette.border.d2d(),
        );

        let btn_y = (TRACE_HEADER_H - 26.0) * 0.5;
        let mut x = PAD;
        for (label, w, target, enabled) in [
            ("Refresh", 70.0, TraceTarget::Refresh, self.is_live),
            ("Clear", 58.0, TraceTarget::Clear, !self.raw_text.is_empty()),
            (
                "Export...",
                74.0,
                TraceTarget::Export,
                !self.raw_text.is_empty(),
            ),
            ("Copy", 56.0, TraceTarget::Copy, !self.raw_text.is_empty()),
        ] {
            self.draw_btn(RectF::new(x, btn_y, w, 26.0), label, target, enabled, false);
            x += w + 6.0;
        }

        // Right-aligned Level dropdown + All / None.
        let none_rect = RectF::new(w_dip - PAD - 52.0, btn_y, 52.0, 26.0);
        let all_rect = RectF::new(none_rect.x - 46.0, btn_y, 40.0, 26.0);
        let level_label = TRACE_LEVELS
            .iter()
            .find(|(l, _)| *l == self.filter.max_level)
            .map_or("Info", |(_, s)| *s);
        let level_rect = RectF::new(all_rect.x - 118.0, btn_y, 110.0, 26.0);

        self.draw_btn(
            level_rect,
            &format!("Level: {level_label} \u{25BE}"),
            TraceTarget::LevelDropdown,
            self.is_live,
            false,
        );
        self.draw_btn(
            all_rect,
            "All",
            TraceTarget::AllSubsystems,
            self.is_live,
            false,
        );
        self.draw_btn(
            none_rect,
            "None",
            TraceTarget::NoSubsystems,
            self.is_live,
            false,
        );

        // ── 16-Subsystem Toggle Strip (2 rows x 8 pills) ──
        let strip = RectF::new(0.0, TRACE_HEADER_H, w_dip, TRACE_STRIP_H);
        self.canvas.fill_rect(strip, palette.bg_canvas.d2d());
        self.canvas.draw_line(
            0.0,
            strip.bottom(),
            w_dip,
            strip.bottom(),
            1.0,
            palette.border.d2d(),
        );

        let cols = 8usize;
        let gap = 6.0;
        let pill_w = ((w_dip - PAD * 2.0 - gap * ((cols - 1) as f32)) / (cols as f32)).max(44.0);
        let pill_h = 22.0;
        for (idx, (sub, name)) in TRACE_SUBSYSTEMS.iter().enumerate() {
            let row = idx / cols;
            let col = idx % cols;
            let px = PAD + (col as f32) * (pill_w + gap);
            let py = TRACE_HEADER_H + 7.0 + (row as f32) * (pill_h + 6.0);
            let active = self.filter.subsystems.contains(*sub);
            self.draw_btn(
                RectF::new(px, py, pill_w, pill_h),
                name,
                TraceTarget::ToggleSubsystem(idx),
                self.is_live,
                active,
            );
        }

        self.canvas.end_draw();
    }

    fn draw_btn(
        &mut self,
        rect: RectF,
        label: &str,
        target: TraceTarget,
        enabled: bool,
        active: bool,
    ) {
        let palette = self.palette;
        let hovered = enabled && self.hovered == Some(target);
        let pressed = enabled && self.pressed == Some(target);
        let (fill, text_col, border_col) = if !enabled {
            (palette.bg_control, palette.text_muted, Some(palette.border))
        } else if active {
            let f = if pressed {
                palette.accent_pressed
            } else if hovered {
                palette.accent_hover
            } else {
                palette.accent
            };
            (f, palette.accent_text, None)
        } else {
            let f = if pressed {
                palette.bg_pressed
            } else if hovered {
                palette.bg_hover
            } else {
                palette.bg_card
            };
            (f, palette.text_primary, Some(palette.border))
        };

        self.canvas.fill_rounded_rect(rect, 4.0, fill.d2d());
        if let Some(bc) = border_col {
            self.canvas.stroke_rounded_rect(rect, 4.0, 1.0, bc.d2d());
        }
        self.canvas.draw_text(
            label,
            rect,
            TextStyle::Caption,
            TextAlign::Center,
            true,
            text_col.d2d(),
        );
        self.hits.push(TraceHit {
            rect,
            target,
            enabled,
        });
    }
}

impl Drop for TraceWindowState {
    fn drop(&mut self) {
        // SAFETY: Releases GDI font and brush owned by the Debug Trace window.
        unsafe {
            if !self.mono_font.0.is_null() {
                let _ = DeleteObject(self.mono_font.into());
            }
            if !self.edit_bg_brush.0.is_null() {
                let _ = DeleteObject(self.edit_bg_brush.into());
            }
        }
    }
}

fn create_trace_window(
    owner: HWND,
    queue: ToolActionQueue,
    palette: WinPalette,
    snap: &TraceSnapshot,
) -> Option<HWND> {
    // SAFETY: Creates independent modeless Debug Trace window positioned near `owner`.
    unsafe {
        let hinstance = GetModuleHandleW(None).ok()?;
        let dpi = GetDpiForWindow(owner).max(96) as f32;
        let scale = dpi / 96.0;
        let w = (840.0 * scale).round() as i32;
        let h = (540.0 * scale).round() as i32;
        let mut owner_rc = RECT::default();
        let _ = GetWindowRect(owner, &raw mut owner_rc);
        let x = owner_rc.left + 72;
        let y = owner_rc.top + 72;

        let mut payload = TraceCreatePayload {
            owner,
            queue,
            palette,
        };
        let title_w = to_wide(&snap.title);
        let hwnd = CreateWindowExW(
            Default::default(),
            TRACE_CLASS,
            PCWSTR(title_w.as_ptr()),
            WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
            x.max(20),
            y.max(20),
            w,
            h,
            None,
            None,
            Some(hinstance.into()),
            Some((&raw mut payload).cast()),
        )
        .ok()?;
        apply_titlebar_dark_mode(hwnd, palette.is_dark);
        let _ = ShowWindow(hwnd, SW_SHOWNORMAL);
        Some(hwnd)
    }
}

unsafe extern "system" fn trace_wnd_proc(
    hwnd: HWND,
    msg: u32,
    wparam: WPARAM,
    lparam: LPARAM,
) -> LRESULT {
    if msg == WM_CREATE {
        // SAFETY: `lparam` points to `CREATESTRUCTW` holding our `TraceCreatePayload`.
        unsafe {
            let cs = &*(lparam.0 as *const CREATESTRUCTW);
            let payload = &*(cs.lpCreateParams as *const TraceCreatePayload);
            let dpi = GetDpiForWindow(hwnd).max(96) as f32;
            let Ok(canvas) = D2dCanvas::new(hwnd, dpi) else {
                return LRESULT(-1);
            };
            let edit = create_readonly_multiline_edit(hwnd, true);
            let mut state = Box::new(TraceWindowState {
                hwnd,
                owner: payload.owner,
                queue: Rc::clone(&payload.queue),
                palette: payload.palette,
                canvas,
                edit,
                mono_font: HFONT::default(),
                edit_bg_brush: HBRUSH::default(),
                title: String::new(),
                slug: String::new(),
                is_live: false,
                filter: TraceFilter::default(),
                raw_text: String::new(),
                hits: Vec::new(),
                hovered: None,
                pressed: None,
                mouse_x: 0.0,
                mouse_y: 0.0,
                tracking_mouse: false,
            });
            state.rebuild_theme_and_font(dpi);
            state.layout_edit();
            SetWindowLongPtrW(hwnd, GWLP_USERDATA, Box::into_raw(state) as isize);
        }
        return LRESULT(0);
    }

    // SAFETY: Retrieves live `TraceWindowState` stored in `GWLP_USERDATA`.
    let ptr = unsafe { GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut TraceWindowState };
    if ptr.is_null() {
        // SAFETY: Default window proc before `WM_CREATE` or after `WM_DESTROY`.
        return unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) };
    }
    // SAFETY: Valid single-threaded state alive until `WM_DESTROY`.
    let st = unsafe { &mut *ptr };

    match msg {
        WM_ERASEBKGND => LRESULT(1),
        WM_PAINT => {
            // SAFETY: Brackets Direct2D rendering with `BeginPaint`/`EndPaint`.
            unsafe {
                let mut ps = Default::default();
                let hdc = BeginPaint(hwnd, &raw mut ps);
                st.paint(hdc);
                let _ = EndPaint(hwnd, &raw const ps);
            }
            LRESULT(0)
        }
        WM_PRINTCLIENT => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            st.paint(hdc);
            LRESULT(0)
        }
        WM_SIZE => {
            st.layout_edit();
            st.invalidate();
            LRESULT(0)
        }
        WM_DPICHANGED => {
            let new_dpi = (wparam.0 & 0xFFFF) as f32;
            st.canvas.set_dpi(new_dpi);
            st.rebuild_theme_and_font(new_dpi);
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
            st.layout_edit();
            st.invalidate();
            LRESULT(0)
        }
        WM_CTLCOLORSTATIC => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            // SAFETY: Applies Fluent text and surface colors to read-only trace `EDIT`.
            unsafe {
                SetTextColor(hdc, st.palette.text_primary.colorref());
                SetBkColor(hdc, st.palette.bg_input.colorref());
            }
            LRESULT(st.edit_bg_brush.0 as isize)
        }
        WM_MOUSEMOVE => {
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
            st.mouse_x = x_dip;
            st.mouse_y = y_dip;
            let next = st.hit_test(x_dip, y_dip).map(|h| h.target);
            if next != st.hovered {
                st.hovered = next;
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_MOUSELEAVE => {
            st.tracking_mouse = false;
            if st.hovered.is_some() {
                st.hovered = None;
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_SETCURSOR => {
            if (lparam.0 & 0xFFFF) == 1 {
                let hand = st
                    .hit_test(st.mouse_x, st.mouse_y)
                    .is_some_and(|h| h.enabled);
                let id = if hand { IDC_HAND } else { IDC_ARROW };
                // SAFETY: Sets standard system cursor.
                unsafe {
                    if let Ok(cur) = LoadCursorW(None, id) {
                        SetCursor(Some(cur));
                        return LRESULT(1);
                    }
                }
            }
            // SAFETY: Default non-client cursor.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_LBUTTONDOWN => {
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if let Some(hit) = st.hit_test(x_dip, y_dip)
                && hit.enabled
            {
                st.pressed = Some(hit.target);
                // SAFETY: Pairs with `ReleaseCapture` on `WM_LBUTTONUP`.
                unsafe {
                    let _ = SetCapture(hwnd);
                }
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_LBUTTONUP => {
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if let Some(pressed) = st.pressed.take() {
                // SAFETY: Releases pointer capture.
                unsafe {
                    let _ = ReleaseCapture();
                }
                if let Some(hit) = st.hit_test(x_dip, y_dip)
                    && hit.enabled
                    && hit.target == pressed
                {
                    match hit.target {
                        TraceTarget::Refresh => {
                            post_tool_action(st.owner, &st.queue, AppAction::TraceRefresh);
                        }
                        TraceTarget::Clear => {
                            post_tool_action(st.owner, &st.queue, AppAction::TraceClearView);
                        }
                        TraceTarget::Export => {
                            post_tool_action(st.owner, &st.queue, AppAction::TraceExport);
                        }
                        TraceTarget::Copy => copy_to_clipboard(hwnd, &st.raw_text),
                        TraceTarget::LevelDropdown => {
                            let labels: Vec<String> =
                                TRACE_LEVELS.iter().map(|(_, s)| (*s).to_owned()).collect();
                            let cur_idx = TRACE_LEVELS
                                .iter()
                                .position(|(l, _)| *l == st.filter.max_level)
                                .unwrap_or(2);
                            if let Some(idx) = show_popup_choices(
                                hwnd,
                                hit.rect,
                                st.dpi_scale(),
                                &labels,
                                Some(cur_idx),
                            ) {
                                let mut next = st.filter;
                                next.max_level = TRACE_LEVELS[idx].0;
                                st.filter = next;
                                post_tool_action(
                                    st.owner,
                                    &st.queue,
                                    AppAction::TraceSetFilter(next),
                                );
                            }
                        }
                        TraceTarget::AllSubsystems => {
                            let next = TraceFilter::new(TraceSubsystem::ALL, st.filter.max_level);
                            st.filter = next;
                            post_tool_action(st.owner, &st.queue, AppAction::TraceSetFilter(next));
                        }
                        TraceTarget::NoSubsystems => {
                            let next = TraceFilter::new(TraceSubsystem::NONE, st.filter.max_level);
                            st.filter = next;
                            post_tool_action(st.owner, &st.queue, AppAction::TraceSetFilter(next));
                        }
                        TraceTarget::ToggleSubsystem(idx) => {
                            let bit = TRACE_SUBSYSTEMS[idx].0;
                            let mut next = st.filter;
                            next.subsystems = if next.subsystems.contains(bit) {
                                next.subsystems.without(bit)
                            } else {
                                next.subsystems.union(bit)
                            };
                            st.filter = next;
                            post_tool_action(st.owner, &st.queue, AppAction::TraceSetFilter(next));
                        }
                    }
                }
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_CLOSE => {
            // SAFETY: Destroys modeless Debug Trace window.
            unsafe {
                let _ = DestroyWindow(hwnd);
            }
            LRESULT(0)
        }
        WM_DESTROY => {
            // SAFETY: Reclaims boxed `TraceWindowState`.
            unsafe {
                SetWindowLongPtrW(hwnd, GWLP_USERDATA, 0);
                drop(Box::from_raw(ptr));
            }
            LRESULT(0)
        }
        _ => {
            // SAFETY: Default window proc.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
    }
}

// ═════════════════════════════════════════════════════════════════════════════
// Shared GDI / EDIT Helpers
// ═════════════════════════════════════════════════════════════════════════════

unsafe fn create_readonly_multiline_edit(parent: HWND, hscroll: bool) -> HWND {
    let mut style = WS_CHILD
        | WS_VISIBLE
        | WS_CLIPSIBLINGS
        | WS_VSCROLL
        | WINDOW_STYLE((ES_MULTILINE | ES_READONLY | ES_AUTOVSCROLL) as u32);
    if hscroll {
        style |= WS_HSCROLL | WINDOW_STYLE(ES_AUTOHSCROLL as u32);
    }
    // SAFETY: Standard Win32 multiline read-only `EDIT` with unlimited text buffer.
    unsafe {
        let Ok(edit) = CreateWindowExW(
            WINDOW_EX_STYLE(0),
            w!("EDIT"),
            w!(""),
            style,
            0,
            0,
            100,
            100,
            Some(parent),
            None,
            None,
            None,
        ) else {
            return HWND::default();
        };
        let _ = SendMessageW(edit, EM_SETLIMITTEXT, Some(WPARAM(0)), Some(LPARAM(0)));
        edit
    }
}

fn create_mono_font(dpi: f32, size_dip: f32) -> HFONT {
    let height = -((size_dip * dpi / 96.0).round() as i32);
    // SAFETY: Creates ClearType `Consolas` monospace font for Win32 `EDIT` controls.
    unsafe {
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
            FONT_QUALITY(5),
            0,
            w!("Consolas"),
        )
    }
}

fn set_edit_text_crlf(edit: HWND, text: &str, scroll_to_end: bool) {
    let mut normalized = String::with_capacity(text.len() + text.len() / 16);
    let mut prev_cr = false;
    for ch in text.chars() {
        match ch {
            '\r' => {
                normalized.push('\r');
                prev_cr = true;
            }
            '\n' => {
                if !prev_cr {
                    normalized.push('\r');
                }
                normalized.push('\n');
                prev_cr = false;
            }
            other => {
                normalized.push(other);
                prev_cr = false;
            }
        }
    }
    let wide = to_wide(&normalized);
    // SAFETY: Valid NUL-terminated UTF-16 buffer.
    unsafe {
        let _ = SetWindowTextW(edit, PCWSTR(wide.as_ptr()));
        if scroll_to_end {
            let end = wide.len().saturating_sub(1);
            let _ = SendMessageW(
                edit,
                EM_SETSEL,
                Some(WPARAM(end)),
                Some(LPARAM(end as isize)),
            );
            let _ = SendMessageW(edit, EM_SCROLLCARET, None, None);
        }
    }
}

fn lparam_to_dip(lparam: LPARAM, scale: f32) -> (f32, f32) {
    let raw = lparam.0 as u32;
    let x = (raw & 0xFFFF) as i16 as f32;
    let y = ((raw >> 16) & 0xFFFF) as i16 as f32;
    (x / scale, y / scale)
}
