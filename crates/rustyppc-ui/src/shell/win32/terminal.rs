//! Hardware-accelerated Direct2D VT100 terminal child window backed by [`vt100`].
//!
//! Shared by both the docked Serial Console pane inside the main window and the floating
//! Serial Console window so both surfaces provide identical VT100/xterm emulation, ANSI color
//! rendering, mouse selection, scrollback navigation, and keyboard/clipboard input.

use std::rc::Rc;
use std::sync::Once;

use rustyppc_ui::core::controller::AppAction;
use rustyppc_ui::core::runtime::{SerialConsoleHandle, TerminalGrid};
use windows::Win32::Foundation::{HWND, LPARAM, LRESULT, RECT, WPARAM};
use windows::Win32::Graphics::Gdi::{BeginPaint, EndPaint, InvalidateRect, PAINTSTRUCT};
use windows::Win32::System::LibraryLoader::GetModuleHandleW;
use windows::Win32::UI::Controls::SetScrollInfo;
use windows::Win32::UI::HiDpi::GetDpiForWindow;
use windows::Win32::UI::Input::KeyboardAndMouse::{
    GetFocus, GetKeyState, ReleaseCapture, SetCapture, SetFocus, VK_CONTROL, VK_DELETE, VK_DOWN,
    VK_END, VK_ESCAPE, VK_HOME, VK_INSERT, VK_LEFT, VK_NEXT, VK_PRIOR, VK_RIGHT, VK_SHIFT, VK_UP,
};
use windows::Win32::UI::WindowsAndMessaging::{
    CREATESTRUCTW, CS_DBLCLKS, CS_HREDRAW, CS_VREDRAW, CreateWindowExW, DLGC_WANTALLKEYS,
    DLGC_WANTCHARS, DefWindowProcW, GWLP_USERDATA, GetClientRect, GetScrollInfo, GetWindowLongPtrW,
    IDC_IBEAM, IsWindow, IsWindowVisible, LoadCursorW, PostMessageW, RegisterClassExW, SB_BOTTOM,
    SB_LINEDOWN, SB_LINEUP, SB_PAGEDOWN, SB_PAGEUP, SB_THUMBPOSITION, SB_THUMBTRACK, SB_TOP,
    SB_VERT, SCROLLINFO, SIF_ALL, SIF_PAGE, SIF_POS, SIF_RANGE, SIF_TRACKPOS, SetCursor,
    SetWindowLongPtrW, WINDOW_EX_STYLE, WM_CAPTURECHANGED, WM_CHAR, WM_CREATE, WM_DESTROY,
    WM_ERASEBKGND, WM_GETDLGCODE, WM_KEYDOWN, WM_KILLFOCUS, WM_LBUTTONDBLCLK, WM_LBUTTONDOWN,
    WM_LBUTTONUP, WM_MOUSEMOVE, WM_MOUSEWHEEL, WM_PAINT, WM_PASTE, WM_PRINTCLIENT, WM_RBUTTONUP,
    WM_SETCURSOR, WM_SETFOCUS, WM_SHOWWINDOW, WM_SIZE, WM_VSCROLL, WNDCLASSEXW, WS_CHILD,
    WS_CLIPSIBLINGS, WS_VISIBLE, WS_VSCROLL,
};
use windows::core::{PCWSTR, w};

use crate::shell::win32::effects::{copy_to_clipboard, read_clipboard_text};
use crate::shell::win32::gfx::{D2dCanvas, RectF, TextAlign, TextStyle};
use crate::shell::win32::theme::{Rgb, WinPalette, apply_control_dark_scrollbar};
use crate::shell::win32::tools::{ToolActionQueue, WM_APP_TOOL_ACTION};

const TERMINAL_CLASS: PCWSTR = w!("RustyPPC.VtTerminal");
static REGISTER_TERMINAL_ONCE: Once = Once::new();

const TERM_PAD_X: f32 = 8.0;
const TERM_PAD_Y: f32 = 6.0;
const WHEEL_LINES_PER_NOTCH: usize = 3;

struct TerminalCreatePayload {
    owner: HWND,
    queue: ToolActionQueue,
    palette: WinPalette,
}

struct VtTerminalState {
    hwnd: HWND,
    owner: HWND,
    queue: ToolActionQueue,
    palette: WinPalette,
    canvas: D2dCanvas,
    cell_w: f32,
    cell_h: f32,
    slug: String,
    handle: Option<SerialConsoleHandle>,
    can_send: bool,
    placeholder: String,
    last_seq: u64,
    scrollback_offset: usize,
    grid: Option<TerminalGrid>,
    selection: Option<((u16, u16), (u16, u16))>,
    selecting: bool,
    focused: bool,
}

impl VtTerminalState {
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

    fn desired_grid_dims(&self) -> (u16, u16) {
        let (w_px, h_px) = self.client_size_px();
        let scale = self.dpi_scale();
        let w_dip = (w_px as f32 / scale - TERM_PAD_X * 2.0).max(0.0);
        let h_dip = (h_px as f32 / scale - TERM_PAD_Y * 2.0).max(0.0);
        let cols = (w_dip / self.cell_w).floor().clamp(20.0, 240.0) as u16;
        let rows = (h_dip / self.cell_h).floor().clamp(4.0, 120.0) as u16;
        (rows, cols)
    }

    fn sync_size_and_refresh(&mut self, force_snapshot: bool) {
        let Some(ref handle) = self.handle else {
            if self.grid.take().is_some() || force_snapshot {
                self.scrollback_offset = 0;
                self.selection = None;
                self.sync_scrollbar();
                self.invalidate();
            }
            return;
        };

        // Only resize the shared `vt100::Parser` from a visible, laid-out viewport so a hidden
        // docked control never shrinks a floating window's active terminal dimensions.
        // SAFETY: Queries visibility of `self.hwnd` on the UI thread.
        let is_visible = unsafe { IsWindowVisible(self.hwnd).as_bool() };
        let (w_px, h_px) = self.client_size_px();
        let resized = if is_visible && w_px >= 64 && h_px >= 48 {
            let (rows, cols) = self.desired_grid_dims();
            handle.set_size(rows, cols)
        } else {
            false
        };
        let seq = handle.tx_seq();
        if resized || force_snapshot || seq != self.last_seq || self.grid.is_none() {
            let prev_sb_len = self.grid.as_ref().map_or(0, |g| g.scrollback_len);
            let grid = handle.snapshot_grid(self.scrollback_offset);
            if self.scrollback_offset > 0 && grid.scrollback_len > prev_sb_len {
                // Keep viewport anchored to the same history lines while scrolled up.
                let delta = grid.scrollback_len - prev_sb_len;
                let anchored = (self.scrollback_offset + delta).min(grid.scrollback_len);
                let anchored_grid = handle.snapshot_grid(anchored);
                self.scrollback_offset = anchored_grid.scrollback_offset;
                self.grid = Some(anchored_grid);
            } else {
                self.scrollback_offset = grid.scrollback_offset;
                self.grid = Some(grid);
            }
            self.last_seq = handle.tx_seq();
            if resized {
                self.selection = None;
            }
            self.sync_scrollbar();
            self.invalidate();
        }
    }

    fn set_scrollback_offset(&mut self, next_offset: usize) {
        let max_sb = self.grid.as_ref().map_or(0, |g| g.scrollback_len);
        let clamped = next_offset.min(max_sb);
        if clamped == self.scrollback_offset {
            return;
        }
        self.scrollback_offset = clamped;
        self.selection = None;
        if let Some(ref handle) = self.handle {
            let grid = handle.snapshot_grid(self.scrollback_offset);
            self.scrollback_offset = grid.scrollback_offset;
            self.grid = Some(grid);
        }
        self.sync_scrollbar();
        self.invalidate();
    }

    fn sync_scrollbar(&self) {
        let (rows, sb_len, sb_off) = self.grid.as_ref().map_or((24usize, 0usize, 0usize), |g| {
            (usize::from(g.rows), g.scrollback_len, g.scrollback_offset)
        });
        let total = sb_len.saturating_add(rows);
        let max_idx = total.saturating_sub(1) as i32;
        let pos = sb_len.saturating_sub(sb_off) as i32;
        let si = SCROLLINFO {
            cbSize: std::mem::size_of::<SCROLLINFO>() as u32,
            fMask: SIF_RANGE | SIF_PAGE | SIF_POS,
            nMin: 0,
            nMax: max_idx,
            nPage: rows as u32,
            nPos: pos,
            nTrackPos: 0,
        };
        // SAFETY: Updates this terminal control's standard vertical scrollbar.
        unsafe {
            SetScrollInfo(self.hwnd, SB_VERT, &raw const si, true);
        }
    }

    fn invalidate(&self) {
        // SAFETY: Requests repaint of `self.hwnd`.
        unsafe {
            let _ = InvalidateRect(Some(self.hwnd), None, false);
        }
    }

    fn post_action(&self, action: AppAction) {
        self.queue.borrow_mut().push_back(action);
        // SAFETY: Posts wake notification to the owner main window on the same UI thread.
        unsafe {
            let _ = PostMessageW(Some(self.owner), WM_APP_TOOL_ACTION, WPARAM(0), LPARAM(0));
        }
    }

    fn send_serial_bytes(&mut self, bytes: Vec<u8>) {
        if !self.can_send || bytes.is_empty() {
            return;
        }
        if self.scrollback_offset != 0 {
            self.set_scrollback_offset(0);
        }
        if self.selection.take().is_some() {
            self.invalidate();
        }
        self.post_action(AppAction::SerialSendBytes(bytes));
    }

    fn paste_clipboard(&mut self) {
        if !self.can_send {
            return;
        }
        let Some(text) = read_clipboard_text(self.hwnd) else {
            return;
        };
        let mut bytes = Vec::with_capacity(text.len());
        let mut prev_cr = false;
        for ch in text.chars() {
            match ch {
                '\r' => {
                    bytes.push(b'\r');
                    prev_cr = true;
                }
                '\n' => {
                    if !prev_cr {
                        bytes.push(b'\r');
                    }
                    prev_cr = false;
                }
                '\x08' | '\t' => {
                    bytes.push(ch as u8);
                    prev_cr = false;
                }
                other if !other.is_control() => {
                    let mut buf = [0u8; 4];
                    bytes.extend_from_slice(other.encode_utf8(&mut buf).as_bytes());
                    prev_cr = false;
                }
                _ => {
                    prev_cr = false;
                }
            }
        }
        self.send_serial_bytes(bytes);
    }

    fn selected_text(&self) -> Option<String> {
        let (a, b) = self.selection?;
        let grid = self.grid.as_ref()?;
        let s = grid.extract_selection(a, b);
        (!s.is_empty()).then_some(s)
    }

    fn copy_selection_or_all(&self) {
        if let Some(sel) = self.selected_text() {
            copy_to_clipboard(self.hwnd, &sel);
        } else if let Some(ref handle) = self.handle {
            let all = handle.output_text();
            if !all.is_empty() {
                copy_to_clipboard(self.hwnd, &all);
            }
        }
    }

    fn hit_cell(&self, lparam: LPARAM) -> Option<(u16, u16)> {
        let grid = self.grid.as_ref()?;
        if grid.rows == 0 || grid.cols == 0 {
            return None;
        }
        let scale = self.dpi_scale();
        let raw = lparam.0 as u32;
        let x_dip = ((raw & 0xFFFF) as i16) as f32 / scale;
        let y_dip = (((raw >> 16) & 0xFFFF) as i16) as f32 / scale;
        let col = ((x_dip - TERM_PAD_X) / self.cell_w)
            .floor()
            .clamp(0.0, (grid.cols - 1) as f32) as u16;
        let row = ((y_dip - TERM_PAD_Y) / self.cell_h)
            .floor()
            .clamp(0.0, (grid.rows - 1) as f32) as u16;
        Some((row, col))
    }

    fn normalized_selection(&self) -> Option<((u16, u16), (u16, u16))> {
        let (a, b) = self.selection?;
        Some(if a <= b { (a, b) } else { (b, a) })
    }

    fn paint(&mut self, hdc: windows::Win32::Graphics::Gdi::HDC) {
        let (w_px, h_px) = self.client_size_px();
        if w_px == 0 || h_px == 0 {
            return;
        }
        let scale = self.dpi_scale();
        let w_dip = w_px as f32 / scale;
        let h_dip = h_px as f32 / scale;
        let default_bg = terminal_default_bg(self.palette);
        let default_fg = terminal_default_fg(self.palette);

        if !self.canvas.begin_draw(hdc, w_px, h_px, default_bg) {
            return;
        }

        let Some(ref grid) = self.grid else {
            self.canvas.draw_text(
                &self.placeholder,
                RectF::new(12.0, 0.0, (w_dip - 24.0).max(40.0), h_dip),
                TextStyle::Body,
                TextAlign::Center,
                true,
                self.palette.text_muted.d2d(),
            );
            self.canvas.end_draw();
            return;
        };

        let sel = self.normalized_selection();
        let sel_bg = self
            .palette
            .accent
            .d2d_alpha(if self.palette.is_dark { 0.38 } else { 0.28 });
        let cursor_bg = if self.palette.is_dark {
            self.palette.accent
        } else {
            self.palette.text_primary
        };
        let cursor_fg = if self.palette.is_dark {
            Rgb::new(0x11, 0x11, 0x11)
        } else {
            Rgb::new(0xFF, 0xFF, 0xFF)
        };

        let cw = self.cell_w;
        let ch = self.cell_h;
        let is_dark = self.palette.is_dark;

        // Reusable scratch buffer for batching contiguous text runs per row.
        let mut run_text = String::with_capacity(usize::from(grid.cols));

        for r in 0..grid.rows {
            let y = TERM_PAD_Y + f32::from(r) * ch;
            if y >= h_dip {
                break;
            }

            // Pass 1: cell backgrounds, selection highlight, and cursor block.
            for c in 0..grid.cols {
                let Some(cell) = grid.cell(r, c) else {
                    continue;
                };
                if cell.wide_continuation {
                    continue;
                }
                let span_cols: u16 = if cell.wide && c + 1 < grid.cols { 2 } else { 1 };
                let x = TERM_PAD_X + f32::from(c) * cw;
                let cell_rect = RectF::new(x, y, cw * f32::from(span_cols), ch);

                let (_, bg_rgb) = resolve_cell_colors(
                    cell.fg,
                    cell.bg,
                    cell.bold,
                    cell.dim,
                    cell.inverse,
                    default_fg,
                    default_bg,
                    is_dark,
                );
                if bg_rgb != default_bg {
                    self.canvas.fill_rect(cell_rect, bg_rgb.d2d());
                }
                if let Some((s0, s1)) = sel
                    && (r, c) >= s0
                    && (r, c) <= s1
                {
                    self.canvas.fill_rect(cell_rect, sel_bg);
                }
                if grid.cursor_visible && r == grid.cursor_row && c == grid.cursor_col {
                    if self.focused {
                        self.canvas.fill_rect(cell_rect, cursor_bg.d2d());
                    } else {
                        self.canvas.stroke_rect(cell_rect, 1.25, cursor_bg.d2d());
                    }
                }
            }

            // Pass 2: batched foreground text runs + underlines.
            let mut c = 0u16;
            while c < grid.cols {
                let Some(cell) = grid.cell(r, c) else {
                    c += 1;
                    continue;
                };
                if cell.wide_continuation || cell.text.is_empty() || cell.text == " " {
                    if cell.underline {
                        let (fg_rgb, _) = resolve_cell_colors(
                            cell.fg,
                            cell.bg,
                            cell.bold,
                            cell.dim,
                            cell.inverse,
                            default_fg,
                            default_bg,
                            is_dark,
                        );
                        let x = TERM_PAD_X + f32::from(c) * cw;
                        self.canvas.draw_line(
                            x,
                            y + ch - 2.0,
                            x + cw,
                            y + ch - 2.0,
                            1.0,
                            fg_rgb.d2d(),
                        );
                    }
                    c += 1;
                    continue;
                }

                let is_focused_cursor = grid.cursor_visible
                    && self.focused
                    && r == grid.cursor_row
                    && c == grid.cursor_col;
                let (mut fg_rgb, _) = resolve_cell_colors(
                    cell.fg,
                    cell.bg,
                    cell.bold,
                    cell.dim,
                    cell.inverse,
                    default_fg,
                    default_bg,
                    is_dark,
                );
                if is_focused_cursor {
                    fg_rgb = cursor_fg;
                }
                let bold = cell.bold;
                let italic = cell.italic;
                let underline = cell.underline;

                let run_start = c;
                run_text.clear();
                run_text.push_str(&cell.text);
                let mut run_cols = if cell.wide { 2u16 } else { 1u16 };
                c = c.saturating_add(run_cols);

                // Coalesce narrow single-codepoint cells with identical style into one DirectWrite run.
                if !cell.wide && !is_focused_cursor {
                    while c < grid.cols {
                        let Some(next) = grid.cell(r, c) else {
                            break;
                        };
                        if next.wide || next.wide_continuation {
                            break;
                        }
                        if grid.cursor_visible
                            && self.focused
                            && r == grid.cursor_row
                            && c == grid.cursor_col
                        {
                            break;
                        }
                        let (next_fg, _) = resolve_cell_colors(
                            next.fg,
                            next.bg,
                            next.bold,
                            next.dim,
                            next.inverse,
                            default_fg,
                            default_bg,
                            is_dark,
                        );
                        if next.text.is_empty() {
                            // Bridge a single blank space inside the same run only if underline matches.
                            if next.underline == underline {
                                run_text.push(' ');
                                run_cols += 1;
                                c += 1;
                                continue;
                            }
                            break;
                        }
                        if next_fg != fg_rgb
                            || next.bold != bold
                            || next.italic != italic
                            || next.underline != underline
                        {
                            break;
                        }
                        run_text.push_str(&next.text);
                        run_cols += 1;
                        c += 1;
                    }
                }

                let trimmed_len = run_text.trim_end_matches(' ').len();
                let draw_slice = if underline {
                    run_text.as_str()
                } else {
                    &run_text[..trimmed_len]
                };
                if !draw_slice.is_empty() {
                    let x = TERM_PAD_X + f32::from(run_start) * cw;
                    let w = cw * f32::from(run_cols) + 2.0;
                    self.canvas.draw_terminal_run(
                        draw_slice,
                        RectF::new(x, y, w, ch),
                        bold,
                        italic,
                        fg_rgb.d2d(),
                    );
                    if underline {
                        self.canvas.draw_line(
                            x,
                            y + ch - 2.0,
                            x + cw * f32::from(run_cols),
                            y + ch - 2.0,
                            1.0,
                            fg_rgb.d2d(),
                        );
                    }
                }
            }
        }

        // Subtle focus accent border at top when focused so users know keystrokes go to serial.
        if self.focused && self.can_send {
            self.canvas.fill_rect(
                RectF::new(0.0, 0.0, w_dip, 2.0),
                self.palette.accent.d2d_alpha(0.75),
            );
        }

        self.canvas.end_draw();
    }
}

fn register_terminal_class() {
    REGISTER_TERMINAL_ONCE.call_once(|| {
        // SAFETY: Registers the `RustyPPC.VtTerminal` child window class once per process.
        unsafe {
            let Ok(hinstance) = GetModuleHandleW(None) else {
                return;
            };
            let cursor = LoadCursorW(None, IDC_IBEAM).unwrap_or_default();
            let wc = WNDCLASSEXW {
                cbSize: std::mem::size_of::<WNDCLASSEXW>() as u32,
                style: CS_HREDRAW | CS_VREDRAW | CS_DBLCLKS,
                lpfnWndProc: Some(vt_terminal_wnd_proc),
                hInstance: hinstance.into(),
                hCursor: cursor,
                lpszClassName: TERMINAL_CLASS,
                ..Default::default()
            };
            let _ = RegisterClassExW(&raw const wc);
        }
    });
}

/// Creates a Direct2D VT100 terminal child window hosted inside `parent`.
pub fn create_vt_terminal(
    parent: HWND,
    owner: HWND,
    queue: ToolActionQueue,
    palette: WinPalette,
    visible: bool,
) -> HWND {
    register_terminal_class();
    let mut style = WS_CHILD | WS_CLIPSIBLINGS | WS_VSCROLL;
    if visible {
        style |= WS_VISIBLE;
    }
    let mut payload = TerminalCreatePayload {
        owner,
        queue,
        palette,
    };
    // SAFETY: Standard Win32 child window creation on the UI thread.
    unsafe {
        let Ok(hinstance) = GetModuleHandleW(None) else {
            return HWND::default();
        };
        let Ok(hwnd) = CreateWindowExW(
            WINDOW_EX_STYLE(0),
            TERMINAL_CLASS,
            w!(""),
            style,
            0,
            0,
            100,
            100,
            Some(parent),
            None,
            Some(hinstance.into()),
            Some((&raw mut payload).cast()),
        ) else {
            return HWND::default();
        };
        apply_control_dark_scrollbar(hwnd, palette.is_dark);
        hwnd
    }
}

/// Synchronizes a `VtTerminal` control with the currently selected VM's serial handle and theme.
pub fn sync_vt_terminal(
    hwnd: HWND,
    slug: &str,
    handle: Option<SerialConsoleHandle>,
    can_send: bool,
    placeholder: &str,
    palette: WinPalette,
) {
    if hwnd.0.is_null() {
        return;
    }
    // SAFETY: `hwnd` is a live `RustyPPC.VtTerminal` on the UI thread.
    let ptr = unsafe {
        if !IsWindow(Some(hwnd)).as_bool() {
            return;
        }
        GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut VtTerminalState
    };
    if ptr.is_null() {
        return;
    }
    // SAFETY: Single-threaded UI mutation.
    let st = unsafe { &mut *ptr };

    let mut force = false;
    if st.palette.is_dark != palette.is_dark
        || st.palette.accent != palette.accent
        || st.palette.bg_input != palette.bg_input
    {
        st.palette = palette;
        apply_control_dark_scrollbar(hwnd, palette.is_dark);
        force = true;
    }
    if st.slug != slug {
        st.slug = slug.to_owned();
        st.scrollback_offset = 0;
        st.selection = None;
        st.last_seq = u64::MAX;
        force = true;
    }
    if st.can_send != can_send || st.placeholder != placeholder {
        st.can_send = can_send;
        st.placeholder = placeholder.to_owned();
        force = true;
    }
    let handle_changed = match (&st.handle, &handle) {
        (Some(a), Some(b)) => !a.ptr_eq(b),
        (None, None) => false,
        _ => true,
    };
    st.handle = handle;
    if handle_changed {
        st.scrollback_offset = 0;
        st.selection = None;
        st.last_seq = u64::MAX;
        force = true;
    }
    st.sync_size_and_refresh(force);
}

/// Updates DPI scaling and monospace cell metrics on a `VtTerminal` child window.
pub fn set_vt_terminal_dpi(hwnd: HWND, dpi: f32) {
    if hwnd.0.is_null() {
        return;
    }
    // SAFETY: Queries `VtTerminalState` on the UI thread.
    let ptr = unsafe {
        if !IsWindow(Some(hwnd)).as_bool() {
            return;
        }
        GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut VtTerminalState
    };
    if ptr.is_null() {
        return;
    }
    // SAFETY: Single-threaded UI mutation.
    let st = unsafe { &mut *ptr };
    st.canvas.set_dpi(dpi);
    let (cw, ch) = st.canvas.measure_terminal_cell();
    st.cell_w = cw;
    st.cell_h = ch;
    st.sync_size_and_refresh(true);
}

/// Returns currently selected plain text in `hwnd`, if any.
pub fn vt_terminal_selected_text(hwnd: HWND) -> Option<String> {
    if hwnd.0.is_null() {
        return None;
    }
    // SAFETY: Queries `VtTerminalState` on the UI thread.
    let ptr = unsafe {
        if !IsWindow(Some(hwnd)).as_bool() {
            return None;
        }
        GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut VtTerminalState
    };
    if ptr.is_null() {
        return None;
    }
    // SAFETY: Single-threaded read.
    unsafe { (*ptr).selected_text() }
}

unsafe extern "system" fn vt_terminal_wnd_proc(
    hwnd: HWND,
    msg: u32,
    wparam: WPARAM,
    lparam: LPARAM,
) -> LRESULT {
    if msg == WM_CREATE {
        // SAFETY: `lparam` points to `CREATESTRUCTW` holding our `TerminalCreatePayload`.
        unsafe {
            let cs = &*(lparam.0 as *const CREATESTRUCTW);
            let payload = &*(cs.lpCreateParams as *const TerminalCreatePayload);
            let dpi = GetDpiForWindow(hwnd).max(96) as f32;
            let Ok(canvas) = D2dCanvas::new(hwnd, dpi) else {
                return LRESULT(-1);
            };
            let (cell_w, cell_h) = canvas.measure_terminal_cell();
            let focused = GetFocus() == hwnd;
            let state = Box::new(VtTerminalState {
                hwnd,
                owner: payload.owner,
                queue: Rc::clone(&payload.queue),
                palette: payload.palette,
                canvas,
                cell_w,
                cell_h,
                slug: String::new(),
                handle: None,
                can_send: false,
                placeholder: String::new(),
                last_seq: u64::MAX,
                scrollback_offset: 0,
                grid: None,
                selection: None,
                selecting: false,
                focused,
            });
            SetWindowLongPtrW(hwnd, GWLP_USERDATA, Box::into_raw(state) as isize);
            return LRESULT(0);
        }
    }

    // SAFETY: Reads boxed `VtTerminalState` pointer from `GWLP_USERDATA`.
    let ptr = unsafe { GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut VtTerminalState };
    if ptr.is_null() {
        // SAFETY: Standard fallback before `WM_CREATE` or after `WM_DESTROY`.
        return unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) };
    }
    // SAFETY: Single-threaded Win32 UI message handler.
    let st = unsafe { &mut *ptr };

    match msg {
        WM_ERASEBKGND => LRESULT(1),
        WM_GETDLGCODE => LRESULT((DLGC_WANTALLKEYS | DLGC_WANTCHARS) as isize),
        WM_SETCURSOR => {
            if (lparam.0 as u32 & 0xFFFF) == 1 {
                // SAFETY: Shows I-beam cursor over the terminal client area.
                unsafe {
                    if let Ok(cur) = LoadCursorW(None, IDC_IBEAM) {
                        SetCursor(Some(cur));
                    }
                }
                return LRESULT(1);
            }
            // SAFETY: Default cursor for non-client scrollbar area.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_SIZE => {
            st.sync_size_and_refresh(true);
            LRESULT(0)
        }
        WM_SHOWWINDOW => {
            if wparam.0 != 0 {
                st.sync_size_and_refresh(true);
            }
            LRESULT(0)
        }
        WM_SETFOCUS => {
            st.focused = true;
            st.invalidate();
            LRESULT(0)
        }
        WM_KILLFOCUS => {
            st.focused = false;
            st.invalidate();
            LRESULT(0)
        }
        WM_PAINT => {
            let mut ps = PAINTSTRUCT::default();
            // SAFETY: Standard Win32 paint lifecycle.
            unsafe {
                let hdc = BeginPaint(hwnd, &raw mut ps);
                st.paint(hdc);
                let _ = EndPaint(hwnd, &raw const ps);
            }
            LRESULT(0)
        }
        WM_PRINTCLIENT => {
            let hdc = windows::Win32::Graphics::Gdi::HDC(wparam.0 as *mut core::ffi::c_void);
            st.paint(hdc);
            LRESULT(0)
        }
        WM_LBUTTONDOWN => {
            // SAFETY: Focuses terminal on click.
            unsafe {
                let _ = SetFocus(Some(hwnd));
            }
            if let Some(pos) = st.hit_cell(lparam) {
                // SAFETY: Captures mouse for drag selection, released on `WM_LBUTTONUP`.
                unsafe {
                    SetCapture(hwnd);
                }
                st.selection = Some((pos, pos));
                st.selecting = true;
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_CAPTURECHANGED => {
            st.selecting = false;
            LRESULT(0)
        }
        WM_MOUSEMOVE => {
            if st.selecting
                && let Some(pos) = st.hit_cell(lparam)
                && let Some((anchor, _)) = st.selection
            {
                st.selection = Some((anchor, pos));
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_LBUTTONUP => {
            if st.selecting {
                st.selecting = false;
                // SAFETY: Releases selection drag capture.
                unsafe {
                    let _ = ReleaseCapture();
                }
                if let Some((a, b)) = st.selection
                    && a == b
                {
                    st.selection = None;
                    st.invalidate();
                }
            }
            LRESULT(0)
        }
        WM_LBUTTONDBLCLK => {
            // SAFETY: Focuses terminal on double-click word select.
            unsafe {
                let _ = SetFocus(Some(hwnd));
            }
            if let Some((r, c)) = st.hit_cell(lparam)
                && let Some(ref grid) = st.grid
            {
                st.selection = grid.word_bounds_at(r, c);
                st.selecting = false;
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_RBUTTONUP => {
            // SAFETY: Focuses terminal on right-click.
            unsafe {
                let _ = SetFocus(Some(hwnd));
            }
            if let Some(sel) = st.selected_text() {
                copy_to_clipboard(hwnd, &sel);
                st.selection = None;
                st.invalidate();
            } else {
                st.paste_clipboard();
            }
            LRESULT(0)
        }
        WM_MOUSEWHEEL => {
            let delta = ((wparam.0 >> 16) as u16) as i16;
            let notches = (i32::from(delta) / 120).unsigned_abs() as usize;
            let step = notches.max(1) * WHEEL_LINES_PER_NOTCH;
            if delta > 0 {
                st.set_scrollback_offset(st.scrollback_offset.saturating_add(step));
            } else if delta < 0 {
                st.set_scrollback_offset(st.scrollback_offset.saturating_sub(step));
            }
            LRESULT(0)
        }
        WM_VSCROLL => {
            let code = (wparam.0 & 0xFFFF) as i32;
            let rows = st.grid.as_ref().map_or(24usize, |g| usize::from(g.rows));
            let sb_len = st.grid.as_ref().map_or(0usize, |g| g.scrollback_len);
            let page = rows.saturating_sub(1).max(1);
            let next = match code {
                x if x == SB_LINEUP.0 => st.scrollback_offset.saturating_add(1),
                x if x == SB_LINEDOWN.0 => st.scrollback_offset.saturating_sub(1),
                x if x == SB_PAGEUP.0 => st.scrollback_offset.saturating_add(page),
                x if x == SB_PAGEDOWN.0 => st.scrollback_offset.saturating_sub(page),
                x if x == SB_TOP.0 => sb_len,
                x if x == SB_BOTTOM.0 => 0,
                x if x == SB_THUMBTRACK.0 || x == SB_THUMBPOSITION.0 => {
                    let mut si = SCROLLINFO {
                        cbSize: std::mem::size_of::<SCROLLINFO>() as u32,
                        fMask: SIF_ALL | SIF_TRACKPOS,
                        ..Default::default()
                    };
                    // SAFETY: Queries live scrollbar thumb track position.
                    let track = unsafe {
                        if GetScrollInfo(hwnd, SB_VERT, &raw mut si).is_ok() {
                            si.nTrackPos.max(0) as usize
                        } else {
                            sb_len.saturating_sub(st.scrollback_offset)
                        }
                    };
                    sb_len.saturating_sub(track)
                }
                _ => st.scrollback_offset,
            };
            st.set_scrollback_offset(next);
            LRESULT(0)
        }
        WM_KEYDOWN => {
            let vk = (wparam.0 & 0xFFFF) as u16;
            // SAFETY: Queries keyboard modifier state on the UI thread.
            let ctrl_down = unsafe { (GetKeyState(i32::from(VK_CONTROL.0)) & (1 << 15)) != 0 };
            let shift_down = unsafe { (GetKeyState(i32::from(VK_SHIFT.0)) & (1 << 15)) != 0 };

            if (ctrl_down && shift_down && vk == b'C' as u16) || (ctrl_down && vk == VK_INSERT.0) {
                st.copy_selection_or_all();
                return LRESULT(0);
            }
            if (ctrl_down && vk == b'V' as u16) || (shift_down && vk == VK_INSERT.0) {
                st.paste_clipboard();
                return LRESULT(0);
            }
            if shift_down && vk == VK_PRIOR.0 {
                let half = st
                    .grid
                    .as_ref()
                    .map_or(12, |g| (usize::from(g.rows) / 2).max(1));
                st.set_scrollback_offset(st.scrollback_offset.saturating_add(half));
                return LRESULT(0);
            }
            if shift_down && vk == VK_NEXT.0 {
                let half = st
                    .grid
                    .as_ref()
                    .map_or(12, |g| (usize::from(g.rows) / 2).max(1));
                st.set_scrollback_offset(st.scrollback_offset.saturating_sub(half));
                return LRESULT(0);
            }

            let app_cursor = st.grid.as_ref().is_some_and(|g| g.application_cursor);
            let seq: Option<&[u8]> = match vk {
                x if x == VK_UP.0 => Some(if app_cursor { b"\x1bOA" } else { b"\x1b[A" }),
                x if x == VK_DOWN.0 => Some(if app_cursor { b"\x1bOB" } else { b"\x1b[B" }),
                x if x == VK_RIGHT.0 => Some(if app_cursor { b"\x1bOC" } else { b"\x1b[C" }),
                x if x == VK_LEFT.0 => Some(if app_cursor { b"\x1bOD" } else { b"\x1b[D" }),
                x if x == VK_HOME.0 => Some(b"\x1b[H"),
                x if x == VK_END.0 => Some(b"\x1b[F"),
                x if x == VK_PRIOR.0 => Some(b"\x1b[5~"),
                x if x == VK_NEXT.0 => Some(b"\x1b[6~"),
                x if x == VK_DELETE.0 => Some(b"\x7f"),
                x if x == VK_ESCAPE.0 => Some(b"\x1b"),
                _ => None,
            };
            if let Some(bytes) = seq {
                st.send_serial_bytes(bytes.to_vec());
            }
            LRESULT(0)
        }
        WM_CHAR => {
            let code = (wparam.0 & 0xFFFF) as u32;
            // SAFETY: Queries Shift state to distinguish `Ctrl+Shift+C` (copy) from `Ctrl+C`.
            let shift_down = unsafe { (GetKeyState(i32::from(VK_SHIFT.0)) & (1 << 15)) != 0 };
            // Skip Ctrl+V and Ctrl+Shift+C (both handled in WM_KEYDOWN).
            if code == 0x16 || (code == 0x03 && shift_down) {
                return LRESULT(0);
            }
            if code == 0x0D
                || code == 0x08
                || code == 0x09
                || (0x01..=0x1A).contains(&code)
                || (0x1C..=0x1F).contains(&code)
            {
                st.send_serial_bytes(vec![code as u8]);
            } else if let Some(ch) = char::from_u32(code)
                && !ch.is_control()
            {
                let mut buf = [0u8; 4];
                st.send_serial_bytes(ch.encode_utf8(&mut buf).as_bytes().to_vec());
            }
            LRESULT(0)
        }
        WM_PASTE => {
            st.paste_clipboard();
            LRESULT(0)
        }
        WM_DESTROY => {
            // SAFETY: Reclaims boxed `VtTerminalState`.
            unsafe {
                SetWindowLongPtrW(hwnd, GWLP_USERDATA, 0);
                drop(Box::from_raw(ptr));
            }
            LRESULT(0)
        }
        _ => {
            // SAFETY: Standard fallback.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
    }
}

fn terminal_default_bg(palette: WinPalette) -> Rgb {
    if palette.is_dark {
        Rgb::new(0x14, 0x14, 0x14)
    } else {
        Rgb::new(0xFB, 0xFB, 0xFB)
    }
}

fn terminal_default_fg(palette: WinPalette) -> Rgb {
    if palette.is_dark {
        Rgb::new(0xE8, 0xE8, 0xE8)
    } else {
        Rgb::new(0x1E, 0x1E, 0x1E)
    }
}

#[allow(clippy::too_many_arguments)]
fn resolve_cell_colors(
    fg: vt100::Color,
    bg: vt100::Color,
    bold: bool,
    dim: bool,
    inverse: bool,
    default_fg: Rgb,
    default_bg: Rgb,
    is_dark: bool,
) -> (Rgb, Rgb) {
    let fg_resolved = match fg {
        vt100::Color::Default => default_fg,
        vt100::Color::Idx(idx) => {
            let eff = if bold && idx < 8 { idx + 8 } else { idx };
            ansi_256_color(eff, is_dark)
        }
        vt100::Color::Rgb(r, g, b) => Rgb::new(r, g, b),
    };
    let bg_resolved = match bg {
        vt100::Color::Default => default_bg,
        vt100::Color::Idx(idx) => ansi_256_color(idx, is_dark),
        vt100::Color::Rgb(r, g, b) => Rgb::new(r, g, b),
    };
    let (mut out_fg, out_bg) = if inverse {
        (bg_resolved, fg_resolved)
    } else {
        (fg_resolved, bg_resolved)
    };
    if dim {
        out_fg = Rgb::new(
            ((u16::from(out_fg.r) * 2 + u16::from(out_bg.r)) / 3) as u8,
            ((u16::from(out_fg.g) * 2 + u16::from(out_bg.g)) / 3) as u8,
            ((u16::from(out_fg.b) * 2 + u16::from(out_bg.b)) / 3) as u8,
        );
    }
    (out_fg, out_bg)
}

fn ansi_256_color(idx: u8, is_dark: bool) -> Rgb {
    const DARK_16: [Rgb; 16] = [
        Rgb::new(0x1E, 0x1E, 0x1E), // Black
        Rgb::new(0xE0, 0x55, 0x61), // Red
        Rgb::new(0x6C, 0xC6, 0x72), // Green
        Rgb::new(0xE5, 0xC0, 0x7B), // Yellow
        Rgb::new(0x61, 0xAF, 0xEF), // Blue
        Rgb::new(0xC6, 0x78, 0xDD), // Magenta
        Rgb::new(0x56, 0xB6, 0xC2), // Cyan
        Rgb::new(0xD4, 0xD4, 0xD4), // White
        Rgb::new(0x66, 0x66, 0x66), // Bright Black
        Rgb::new(0xFF, 0x7A, 0x85), // Bright Red
        Rgb::new(0x8E, 0xE2, 0x94), // Bright Green
        Rgb::new(0xFF, 0xDB, 0x99), // Bright Yellow
        Rgb::new(0x82, 0xC8, 0xFF), // Bright Blue
        Rgb::new(0xDE, 0x9C, 0xF2), // Bright Magenta
        Rgb::new(0x76, 0xD7, 0xE2), // Bright Cyan
        Rgb::new(0xFF, 0xFF, 0xFF), // Bright White
    ];
    const LIGHT_16: [Rgb; 16] = [
        Rgb::new(0x1E, 0x1E, 0x1E),
        Rgb::new(0xC4, 0x2B, 0x1C),
        Rgb::new(0x10, 0x7C, 0x10),
        Rgb::new(0x9D, 0x5D, 0x00),
        Rgb::new(0x00, 0x5A, 0x9E),
        Rgb::new(0x88, 0x17, 0x98),
        Rgb::new(0x00, 0x7A, 0x87),
        Rgb::new(0x76, 0x76, 0x76),
        Rgb::new(0x55, 0x55, 0x55),
        Rgb::new(0xE8, 0x11, 0x23),
        Rgb::new(0x13, 0xA1, 0x0E),
        Rgb::new(0xC1, 0x9C, 0x00),
        Rgb::new(0x00, 0x78, 0xD4),
        Rgb::new(0xB4, 0x00, 0x9E),
        Rgb::new(0x00, 0x99, 0xBC),
        Rgb::new(0xCC, 0xCC, 0xCC),
    ];
    if idx < 16 {
        return if is_dark {
            DARK_16[usize::from(idx)]
        } else {
            LIGHT_16[usize::from(idx)]
        };
    }
    if idx < 232 {
        let n = idx - 16;
        let r = n / 36;
        let g = (n % 36) / 6;
        let b = n % 6;
        let level = |v: u8| if v == 0 { 0 } else { 55 + v * 40 };
        return Rgb::new(level(r), level(g), level(b));
    }
    let gray = 8 + (idx - 232) * 10;
    Rgb::new(gray, gray, gray)
}
