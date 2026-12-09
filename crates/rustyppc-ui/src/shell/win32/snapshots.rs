//! Owned modal Win32 Snapshot Manager window (`RPS1` snapshot list, thumbnails, create, restore, delete).

use std::sync::Once;

use rustyppc_ui::core::controller::{AppAction, AppController, Effect};
use rustyppc_ui::core::store::{SnapshotEntry, format_bytes, format_utc_timestamp};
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
    EnableWindow, ReleaseCapture, SetCapture, SetFocus, TME_LEAVE, TRACKMOUSEEVENT,
    TrackMouseEvent, VK_ESCAPE, VK_RETURN,
};
use windows::Win32::UI::WindowsAndMessaging::{
    CREATESTRUCTW, CS_DBLCLKS, CS_HREDRAW, CS_VREDRAW, CreateWindowExW, DefWindowProcW,
    DestroyWindow, DispatchMessageW, ES_AUTOHSCROLL, GWLP_USERDATA, GetClientRect, GetMessageW,
    GetWindowLongPtrW, GetWindowRect, GetWindowTextLengthW, GetWindowTextW, IDC_ARROW, IDC_HAND,
    LoadCursorW, MSG, MoveWindow, RegisterClassExW, SW_HIDE, SW_SHOW, SW_SHOWNORMAL,
    SWP_NOACTIVATE, SWP_NOZORDER, SendMessageW, SetCursor, SetForegroundWindow, SetWindowLongPtrW,
    SetWindowPos, SetWindowTextW, ShowWindow, TranslateMessage, WINDOW_EX_STYLE, WINDOW_STYLE,
    WM_CLOSE, WM_CREATE, WM_CTLCOLOREDIT, WM_DESTROY, WM_DPICHANGED, WM_ERASEBKGND, WM_KEYDOWN,
    WM_LBUTTONDBLCLK, WM_LBUTTONDOWN, WM_LBUTTONUP, WM_MOUSEMOVE, WM_MOUSEWHEEL, WM_PAINT,
    WM_PRINTCLIENT, WM_SETCURSOR, WM_SETFONT, WM_SIZE, WNDCLASSEXW, WS_CAPTION, WS_CHILD,
    WS_CLIPCHILDREN, WS_CLIPSIBLINGS, WS_POPUP, WS_SYSMENU, WS_THICKFRAME,
};
use windows::core::{PCWSTR, w};

use crate::shell::win32::effects::{show_alert, show_confirm};
use crate::shell::win32::gfx::{D2dCanvas, RectF, TextAlign, TextStyle};
use crate::shell::win32::menu::to_wide;
use crate::shell::win32::theme::{Rgb, WinPalette, apply_titlebar_dark_mode};

static REGISTER_ONCE: Once = Once::new();
const SNAPSHOTS_CLASS: PCWSTR = w!("RustyPPC.SnapshotsDialog");

const HEADER_H: f32 = 52.0;
const CREATE_PANEL_H: f32 = 96.0;
const FOOTER_H: f32 = 54.0;
const ROW_H: f32 = 84.0;
const ROW_GAP: f32 = 8.0;
const PAD: f32 = 16.0;

const ID_NAME_EDIT: isize = 701;
const ID_NOTES_EDIT: isize = 702;
const EM_SETCUEBANNER: u32 = 0x1501;

#[derive(Debug, Clone, PartialEq, Eq)]
enum SnapTarget {
    TakeToggle,
    CreateSave,
    CreateCancel,
    SelectRow(String),
    Restore,
    Delete,
    Close,
}

#[derive(Debug, Clone)]
struct SnapHit {
    rect: RectF,
    target: SnapTarget,
    enabled: bool,
}

struct SnapshotsModalState {
    hwnd: HWND,
    ctrl: *mut AppController,
    palette: WinPalette,
    canvas: D2dCanvas,
    name_edit: HWND,
    notes_edit: HWND,
    edit_font: HFONT,
    edit_bg_brush: HBRUSH,
    creating: bool,
    name_rect: RectF,
    notes_rect: RectF,
    selected_id: Option<String>,
    scroll_y: f32,
    content_h: f32,
    hits: Vec<SnapHit>,
    hovered: Option<SnapTarget>,
    pressed: Option<SnapTarget>,
    mouse_x: f32,
    mouse_y: f32,
    tracking_mouse: bool,
    closed: bool,
}

impl SnapshotsModalState {
    fn ctrl(&self) -> &AppController {
        // SAFETY: `ctrl` remains valid throughout the synchronous owned modal loop.
        unsafe { &*self.ctrl }
    }

    fn ctrl_mut(&mut self) -> &mut AppController {
        // SAFETY: Single-threaded UI access while `owner` is disabled during the modal loop.
        unsafe { &mut *self.ctrl }
    }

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
        // SAFETY: Requests repaint of the snapshot dialog client area.
        unsafe {
            let _ = InvalidateRect(Some(self.hwnd), None, false);
        }
    }

    fn rebuild_font(&mut self, dpi: f32) {
        if !self.edit_font.0.is_null() {
            // SAFETY: Releases prior GDI font.
            unsafe {
                let _ = DeleteObject(self.edit_font.into());
            }
        }
        let height = -((13.0 * dpi / 96.0).round() as i32);
        // SAFETY: Creates ClearType `Segoe UI` GDI font for child `EDIT` controls.
        self.edit_font = unsafe {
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
                w!("Segoe UI"),
            )
        };
        // SAFETY: Applies GDI font to both child `EDIT` controls.
        unsafe {
            let _ = SendMessageW(
                self.name_edit,
                WM_SETFONT,
                Some(WPARAM(self.edit_font.0 as usize)),
                Some(LPARAM(1)),
            );
            let _ = SendMessageW(
                self.notes_edit,
                WM_SETFONT,
                Some(WPARAM(self.edit_font.0 as usize)),
                Some(LPARAM(1)),
            );
        }
    }

    fn sync_edits(&self) {
        if !self.creating {
            // SAFETY: Hides inline create inputs when collapsed.
            unsafe {
                let _ = ShowWindow(self.name_edit, SW_HIDE);
                let _ = ShowWindow(self.notes_edit, SW_HIDE);
            }
            return;
        }
        let s = self.dpi_scale();
        for (edit, r) in [
            (self.name_edit, self.name_rect),
            (self.notes_edit, self.notes_rect),
        ] {
            if r.w <= 1.0 || r.h <= 1.0 {
                // SAFETY: Valid child `EDIT`.
                unsafe {
                    let _ = ShowWindow(edit, SW_HIDE);
                }
            } else {
                // SAFETY: Positions child `EDIT` inside its Fluent rounded frame.
                unsafe {
                    let _ = ShowWindow(edit, SW_SHOW);
                    let _ = MoveWindow(
                        edit,
                        (r.x * s).round() as i32,
                        (r.y * s).round() as i32,
                        (r.w * s).round() as i32,
                        (r.h * s).round() as i32,
                        true,
                    );
                }
            }
        }
    }

    fn open_create_panel(&mut self) {
        let next_num = self.ctrl().selected_snapshots().len() + 1;
        let default_name = format!("Snapshot #{next_num}");
        set_window_text(self.name_edit, &default_name);
        set_window_text(self.notes_edit, "");
        self.creating = true;
        self.invalidate();
        // SAFETY: Focuses the name input immediately after opening the create panel.
        unsafe {
            let _ = SetFocus(Some(self.name_edit));
        }
    }

    fn commit_create(&mut self) {
        let raw_name = read_window_text(self.name_edit);
        let name = if raw_name.trim().is_empty() {
            format!("Snapshot #{}", self.ctrl().selected_snapshots().len() + 1)
        } else {
            raw_name.trim().to_owned()
        };
        let notes = read_window_text(self.notes_edit).trim().to_owned();
        let effects = self
            .ctrl_mut()
            .apply(AppAction::SnapshotCreate { name, notes });
        let had_error = self.handle_effects(effects);
        if !had_error {
            self.creating = false;
            self.canvas.invalidate_png_cache();
            self.selected_id = self
                .ctrl()
                .selected_snapshots()
                .first()
                .map(|s| s.id.clone());
            self.sync_edits();
        }
        self.invalidate();
    }

    fn restore_selected(&mut self) {
        let Some(snap_id) = self.selected_id.clone() else {
            return;
        };
        let effects = self.ctrl_mut().apply(AppAction::SnapshotRestore(snap_id));
        let had_error = self.handle_effects(effects);
        if !had_error {
            self.closed = true;
            // SAFETY: Closes Snapshot Manager after restore so the user returns to the paused VM.
            unsafe {
                let _ = DestroyWindow(self.hwnd);
            }
        }
    }

    fn delete_selected(&mut self) {
        let Some(snap_id) = self.selected_id.clone() else {
            return;
        };
        let snap_name = self
            .ctrl()
            .selected_snapshots()
            .into_iter()
            .find(|s| s.id == snap_id)
            .map_or_else(|| snap_id.clone(), |s| s.name);
        let confirmed = show_confirm(
            self.hwnd,
            "Delete Snapshot",
            &format!("Permanently delete snapshot '{snap_name}'?"),
            "Delete",
            true,
        );
        if !confirmed {
            return;
        }
        let effects = self.ctrl_mut().apply(AppAction::SnapshotDelete(snap_id));
        let _ = self.handle_effects(effects);
        self.canvas.invalidate_png_cache();
        self.reconcile_selection();
        self.invalidate();
    }

    fn handle_effects(&self, effects: Vec<Effect>) -> bool {
        let mut had_error = false;
        for effect in effects {
            if let Effect::Alert {
                title,
                body,
                is_error,
            } = effect
            {
                if is_error {
                    had_error = true;
                }
                show_alert(self.hwnd, &title, &body, is_error);
            }
        }
        had_error
    }

    fn reconcile_selection(&mut self) {
        let snaps = self.ctrl().selected_snapshots();
        if let Some(ref cur) = self.selected_id
            && snaps.iter().any(|s| &s.id == cur)
        {
            return;
        }
        self.selected_id = snaps.first().map(|s| s.id.clone());
    }

    fn hit_test(&self, x: f32, y: f32) -> Option<SnapHit> {
        self.hits
            .iter()
            .rev()
            .find(|h| h.rect.contains(x, y))
            .cloned()
    }

    fn paint(&mut self, hdc: HDC) -> bool {
        let (w_px, h_px) = self.client_size_px();
        if w_px == 0 || h_px == 0 {
            return false;
        }
        let scale = self.dpi_scale();
        let w_dip = (w_px as f32) / scale;
        let h_dip = (h_px as f32) / scale;
        let prev_name = self.name_rect;
        let prev_notes = self.notes_rect;

        self.reconcile_selection();
        let snapshots = self.ctrl().selected_snapshots();
        let is_live = self.ctrl().selected_live().is_some();
        let palette = self.palette;

        if !self.canvas.begin_draw(hdc, w_px, h_px, palette.bg_canvas) {
            return false;
        }

        self.hits.clear();
        self.name_rect = RectF::new(0.0, 0.0, 0.0, 0.0);
        self.notes_rect = RectF::new(0.0, 0.0, 0.0, 0.0);

        // ── Header Bar ──
        let header = RectF::new(0.0, 0.0, w_dip, HEADER_H);
        self.canvas.fill_rect(header, palette.bg_sidebar.d2d());
        self.canvas
            .draw_line(0.0, HEADER_H, w_dip, HEADER_H, 1.0, palette.border.d2d());
        let count_label = match snapshots.len() {
            0 => "Snapshots".to_owned(),
            1 => "1 Snapshot".to_owned(),
            n => format!("{n} Snapshots"),
        };
        self.canvas.draw_text(
            &count_label,
            RectF::new(PAD, 0.0, (w_dip - 200.0).max(120.0), HEADER_H),
            TextStyle::SectionTitle,
            TextAlign::Left,
            true,
            palette.text_primary.d2d(),
        );

        let take_btn = RectF::new(w_dip - PAD - 138.0, (HEADER_H - 30.0) * 0.5, 138.0, 30.0);
        self.draw_button(
            take_btn,
            "Take Snapshot",
            SnapTarget::TakeToggle,
            is_live && !self.creating,
            true,
            false,
        );

        // ── Optional Inline Create Panel ──
        let mut list_top = HEADER_H;
        if self.creating {
            let panel = RectF::new(0.0, HEADER_H, w_dip, CREATE_PANEL_H);
            self.canvas.fill_rect(panel, palette.bg_card.d2d());
            self.canvas.draw_line(
                0.0,
                panel.bottom(),
                w_dip,
                panel.bottom(),
                1.0,
                palette.border.d2d(),
            );

            let input_area_w = (w_dip - PAD * 2.0 - 168.0).max(200.0);
            let name_box = RectF::new(PAD, HEADER_H + 12.0, input_area_w, 30.0);
            let notes_box = RectF::new(PAD, HEADER_H + 52.0, input_area_w, 30.0);
            for b in [name_box, notes_box] {
                self.canvas
                    .fill_rounded_rect(b, 5.0, palette.bg_input.d2d());
                self.canvas
                    .stroke_rounded_rect(b, 5.0, 1.0, palette.border.d2d());
            }
            self.name_rect =
                RectF::new(name_box.x + 8.0, name_box.y + 6.0, name_box.w - 16.0, 18.0);
            self.notes_rect = RectF::new(
                notes_box.x + 8.0,
                notes_box.y + 6.0,
                notes_box.w - 16.0,
                18.0,
            );

            let save_btn = RectF::new(w_dip - PAD - 154.0, HEADER_H + 12.0, 72.0, 30.0);
            let cancel_btn = RectF::new(w_dip - PAD - 74.0, HEADER_H + 12.0, 74.0, 30.0);
            self.draw_button(save_btn, "Save", SnapTarget::CreateSave, true, true, false);
            self.draw_button(
                cancel_btn,
                "Cancel",
                SnapTarget::CreateCancel,
                true,
                false,
                false,
            );
            list_top = panel.bottom();
        }

        // ── Scrollable Snapshot List ──
        let list_rect = RectF::new(0.0, list_top, w_dip, (h_dip - list_top - FOOTER_H).max(1.0));
        self.content_h = if snapshots.is_empty() {
            0.0
        } else {
            PAD * 2.0
                + (snapshots.len() as f32) * ROW_H
                + (snapshots.len().saturating_sub(1) as f32) * ROW_GAP
        };
        let max_scroll = (self.content_h - list_rect.h).max(0.0);
        self.scroll_y = self.scroll_y.clamp(0.0, max_scroll);

        self.canvas.push_clip(list_rect);
        if snapshots.is_empty() {
            self.canvas.draw_text(
                "No Snapshots",
                RectF::new(
                    list_rect.x + PAD,
                    list_rect.y + list_rect.h * 0.5 - 14.0,
                    (list_rect.w - PAD * 2.0).max(40.0),
                    28.0,
                ),
                TextStyle::SectionTitle,
                TextAlign::Center,
                true,
                palette.text_muted.d2d(),
            );
        } else {
            let mut y = list_rect.y + PAD - self.scroll_y;
            let row_w = (list_rect.w - PAD * 2.0).max(240.0);
            for entry in &snapshots {
                let row = RectF::new(PAD, y, row_w, ROW_H);
                if row.bottom() >= list_rect.y && row.y <= list_rect.bottom() {
                    self.draw_snapshot_row(entry, row);
                }
                y += ROW_H + ROW_GAP;
            }
        }
        self.canvas.pop_clip();

        // ── Footer Bar ──
        let footer = RectF::new(0.0, h_dip - FOOTER_H, w_dip, FOOTER_H);
        self.canvas.fill_rect(footer, palette.bg_sidebar.d2d());
        self.canvas
            .draw_line(0.0, footer.y, w_dip, footer.y, 1.0, palette.border.d2d());

        let has_sel = self.selected_id.is_some();
        let btn_y = footer.y + (FOOTER_H - 32.0) * 0.5;
        self.draw_button(
            RectF::new(PAD, btn_y, 92.0, 32.0),
            "Restore",
            SnapTarget::Restore,
            has_sel,
            true,
            false,
        );
        self.draw_button(
            RectF::new(PAD + 100.0, btn_y, 84.0, 32.0),
            "Delete",
            SnapTarget::Delete,
            has_sel,
            false,
            true,
        );
        self.draw_button(
            RectF::new(w_dip - PAD - 84.0, btn_y, 84.0, 32.0),
            "Close",
            SnapTarget::Close,
            true,
            false,
            false,
        );

        self.canvas.end_draw();
        self.name_rect != prev_name || self.notes_rect != prev_notes
    }

    fn draw_snapshot_row(&mut self, entry: &SnapshotEntry, row: RectF) {
        let palette = self.palette;
        let selected = self.selected_id.as_deref() == Some(entry.id.as_str());
        let target = SnapTarget::SelectRow(entry.id.clone());
        let hovered = self.hovered.as_ref() == Some(&target);

        let bg = if selected {
            palette.bg_selected
        } else if hovered {
            palette.bg_hover
        } else {
            palette.bg_card
        };
        let border = if selected {
            palette.accent
        } else {
            palette.border
        };
        self.canvas.fill_rounded_rect(row, 8.0, bg.d2d());
        self.canvas.stroke_rounded_rect(row, 8.0, 1.0, border.d2d());

        if selected {
            self.canvas.fill_rounded_rect(
                RectF::new(row.x + 2.0, row.y + 16.0, 3.0, row.h - 32.0),
                1.5,
                palette.accent.d2d(),
            );
        }

        // Thumbnail preview box.
        let thumb = RectF::new(row.x + 12.0, row.y + 10.0, 96.0, 64.0);
        self.canvas
            .fill_rounded_rect(thumb, 4.0, Rgb::new(10, 10, 12).d2d());
        let preview_path = self.ctrl().snapshot_preview_path(&entry.id);
        let drew_preview = preview_path.as_deref().is_some_and(|p| {
            self.canvas.draw_cached_png(
                p,
                RectF::new(thumb.x + 2.0, thumb.y + 2.0, thumb.w - 4.0, thumb.h - 4.0),
            )
        });
        if !drew_preview {
            self.canvas.draw_text(
                "\u{E7F4}",
                thumb,
                TextStyle::Icon,
                TextAlign::Center,
                true,
                palette.text_muted.d2d(),
            );
        }
        self.canvas
            .stroke_rounded_rect(thumb, 4.0, 1.0, palette.border.d2d());

        // Text metadata.
        let tx = thumb.right() + 14.0;
        let tw = (row.right() - tx - 14.0).max(100.0);
        self.canvas.draw_text(
            &entry.name,
            RectF::new(tx, row.y + 12.0, tw, 22.0),
            TextStyle::BodyMedium,
            TextAlign::Left,
            true,
            palette.text_primary.d2d(),
        );

        let res_part = entry
            .resolution
            .map_or(String::new(), |(w, h)| format!(" · {w}x{h}"));
        let meta = format!(
            "{} · {}{res_part}",
            format_utc_timestamp(entry.created_at_unix),
            format_bytes(entry.size_bytes)
        );
        self.canvas.draw_text(
            &meta,
            RectF::new(tx, row.y + 36.0, tw, 18.0),
            TextStyle::Caption,
            TextAlign::Left,
            true,
            palette.text_secondary.d2d(),
        );

        if !entry.notes.trim().is_empty() {
            self.canvas.draw_text(
                entry.notes.trim(),
                RectF::new(tx, row.y + 56.0, tw, 18.0),
                TextStyle::Caption,
                TextAlign::Left,
                true,
                palette.text_muted.d2d(),
            );
        }

        self.hits.push(SnapHit {
            rect: row,
            target,
            enabled: true,
        });
    }

    fn draw_button(
        &mut self,
        rect: RectF,
        label: &str,
        target: SnapTarget,
        enabled: bool,
        primary: bool,
        destructive: bool,
    ) {
        let palette = self.palette;
        let hovered = enabled && self.hovered.as_ref() == Some(&target);
        let pressed = enabled && self.pressed.as_ref() == Some(&target);

        let (fill, text_col, border_col) = if !enabled {
            (palette.bg_control, palette.text_muted, Some(palette.border))
        } else if primary {
            let f = if pressed {
                palette.accent_pressed
            } else if hovered {
                palette.accent_hover
            } else {
                palette.accent
            };
            (f, palette.accent_text, None)
        } else if destructive && (hovered || pressed) {
            (palette.faulted, palette.accent_text, Some(palette.faulted))
        } else {
            let f = if pressed {
                palette.bg_pressed
            } else if hovered {
                palette.bg_hover
            } else {
                palette.bg_control
            };
            (
                f,
                if destructive {
                    palette.faulted
                } else {
                    palette.text_primary
                },
                Some(palette.border_strong),
            )
        };

        self.canvas.fill_rounded_rect(rect, 5.0, fill.d2d());
        if let Some(bc) = border_col {
            self.canvas.stroke_rounded_rect(rect, 5.0, 1.0, bc.d2d());
        }
        self.canvas.draw_text(
            label,
            rect,
            TextStyle::BodyMedium,
            TextAlign::Center,
            true,
            text_col.d2d(),
        );
        self.hits.push(SnapHit {
            rect,
            target,
            enabled,
        });
    }
}

impl Drop for SnapshotsModalState {
    fn drop(&mut self) {
        // SAFETY: Frees GDI font and brush owned by the modal window.
        unsafe {
            if !self.edit_font.0.is_null() {
                let _ = DeleteObject(self.edit_font.into());
            }
            if !self.edit_bg_brush.0.is_null() {
                let _ = DeleteObject(self.edit_bg_brush.into());
            }
        }
    }
}

struct SnapCreatePayload {
    ctrl: *mut AppController,
    palette: WinPalette,
}

/// Opens the Snapshot Manager as an owned modal window centered over `owner`.
pub fn run_snapshots_modal(owner: HWND, ctrl: &mut AppController, palette: WinPalette) {
    let vm_name = ctrl
        .selected_profile()
        .map_or("Virtual Machine", |p| p.vm.name.as_str());
    let title = format!("Snapshot Manager — {vm_name}");

    register_class();

    // SAFETY: Standard Win32 owned-modal lifecycle disabling `owner` during the dialog loop.
    unsafe {
        let Ok(hinstance) = GetModuleHandleW(None) else {
            return;
        };
        let dpi = GetDpiForWindow(owner).max(96) as f32;
        let scale = dpi / 96.0;
        let w = (640.0 * scale).round() as i32;
        let h = (500.0 * scale).round() as i32;

        let mut owner_rc = RECT::default();
        let _ = GetWindowRect(owner, &raw mut owner_rc);
        let x = owner_rc.left + ((owner_rc.right - owner_rc.left) - w) / 2;
        let y = owner_rc.top + ((owner_rc.bottom - owner_rc.top) - h) / 2;

        let mut payload = SnapCreatePayload { ctrl, palette };
        let title_w = to_wide(&title);
        let style = WS_POPUP | WS_CAPTION | WS_SYSMENU | WS_THICKFRAME | WS_CLIPCHILDREN;
        let Ok(hwnd) = CreateWindowExW(
            Default::default(),
            SNAPSHOTS_CLASS,
            PCWSTR(title_w.as_ptr()),
            style,
            x.max(20),
            y.max(20),
            w,
            h,
            Some(owner),
            None,
            Some(hinstance.into()),
            Some((&raw mut payload).cast()),
        ) else {
            return;
        };

        apply_titlebar_dark_mode(hwnd, palette.is_dark);
        let _ = EnableWindow(owner, false);
        let _ = ShowWindow(hwnd, SW_SHOWNORMAL);

        let mut msg = MSG::default();
        loop {
            let ptr = GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *const SnapshotsModalState;
            if ptr.is_null() || (*ptr).closed {
                break;
            }
            let r = GetMessageW(&raw mut msg, None, 0, 0);
            if r.0 <= 0 {
                break;
            }
            let _ = TranslateMessage(&raw const msg);
            DispatchMessageW(&raw const msg);
        }

        let _ = EnableWindow(owner, true);
        let _ = SetForegroundWindow(owner);
    }
}

fn register_class() {
    REGISTER_ONCE.call_once(|| {
        // SAFETY: Registers the Snapshot Manager window class once per process.
        unsafe {
            let Ok(hinstance) = GetModuleHandleW(None) else {
                return;
            };
            let wc = WNDCLASSEXW {
                cbSize: std::mem::size_of::<WNDCLASSEXW>() as u32,
                style: CS_HREDRAW | CS_VREDRAW | CS_DBLCLKS,
                lpfnWndProc: Some(snapshots_wnd_proc),
                hInstance: hinstance.into(),
                hCursor: LoadCursorW(None, IDC_ARROW).unwrap_or_default(),
                lpszClassName: SNAPSHOTS_CLASS,
                ..Default::default()
            };
            let _ = RegisterClassExW(&raw const wc);
        }
    });
}

unsafe extern "system" fn snapshots_wnd_proc(
    hwnd: HWND,
    msg: u32,
    wparam: WPARAM,
    lparam: LPARAM,
) -> LRESULT {
    if msg == WM_CREATE {
        // SAFETY: `lparam` points to `CREATESTRUCTW` holding our `SnapCreatePayload`.
        unsafe {
            let cs = &*(lparam.0 as *const CREATESTRUCTW);
            let payload = &*(cs.lpCreateParams as *const SnapCreatePayload);
            let dpi = GetDpiForWindow(hwnd).max(96) as f32;
            let Ok(canvas) = D2dCanvas::new(hwnd, dpi) else {
                return LRESULT(-1);
            };
            let name_edit = create_child_edit(hwnd, ID_NAME_EDIT, "Snapshot name");
            let notes_edit = create_child_edit(hwnd, ID_NOTES_EDIT, "Notes (optional)");
            let edit_bg_brush = CreateSolidBrush(payload.palette.bg_input.colorref());
            let mut state = Box::new(SnapshotsModalState {
                hwnd,
                ctrl: payload.ctrl,
                palette: payload.palette,
                canvas,
                name_edit,
                notes_edit,
                edit_font: HFONT::default(),
                edit_bg_brush,
                creating: false,
                name_rect: RectF::new(0.0, 0.0, 0.0, 0.0),
                notes_rect: RectF::new(0.0, 0.0, 0.0, 0.0),
                selected_id: None,
                scroll_y: 0.0,
                content_h: 0.0,
                hits: Vec::new(),
                hovered: None,
                pressed: None,
                mouse_x: 0.0,
                mouse_y: 0.0,
                tracking_mouse: false,
                closed: false,
            });
            state.rebuild_font(dpi);
            state.reconcile_selection();
            SetWindowLongPtrW(hwnd, GWLP_USERDATA, Box::into_raw(state) as isize);
        }
        return LRESULT(0);
    }

    // SAFETY: Retrieves live `SnapshotsModalState` stored in `GWLP_USERDATA`.
    let ptr = unsafe { GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut SnapshotsModalState };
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
            let moved = unsafe {
                let mut ps = Default::default();
                let hdc = BeginPaint(hwnd, &raw mut ps);
                let changed = st.paint(hdc);
                let _ = EndPaint(hwnd, &raw const ps);
                changed
            };
            if moved {
                st.sync_edits();
            }
            LRESULT(0)
        }
        WM_PRINTCLIENT => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            let _ = st.paint(hdc);
            LRESULT(0)
        }
        WM_SIZE => {
            st.invalidate();
            LRESULT(0)
        }
        WM_DPICHANGED => {
            let new_dpi = (wparam.0 & 0xFFFF) as f32;
            st.canvas.set_dpi(new_dpi);
            st.rebuild_font(new_dpi);
            // SAFETY: `lparam` holds Windows' suggested DPI-scaled `RECT`.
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
        WM_CTLCOLOREDIT => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            // SAFETY: Applies Fluent text and input colors to child `EDIT` controls.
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
        WM_MOUSEWHEEL => {
            let delta = ((wparam.0 >> 16) as i16) as f32;
            let step = -(delta / 120.0) * 48.0;
            st.scroll_y = (st.scroll_y + step).max(0.0);
            st.invalidate();
            LRESULT(0)
        }
        WM_LBUTTONDOWN => {
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if let Some(hit) = st.hit_test(x_dip, y_dip)
                && hit.enabled
            {
                if let SnapTarget::SelectRow(id) = hit.target {
                    st.selected_id = Some(id);
                    st.invalidate();
                    return LRESULT(0);
                }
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
                // SAFETY: Releases button capture.
                unsafe {
                    let _ = ReleaseCapture();
                }
                if let Some(hit) = st.hit_test(x_dip, y_dip)
                    && hit.enabled
                    && hit.target == pressed
                {
                    match hit.target {
                        SnapTarget::TakeToggle => st.open_create_panel(),
                        SnapTarget::CreateSave => st.commit_create(),
                        SnapTarget::CreateCancel => {
                            st.creating = false;
                            st.sync_edits();
                            st.invalidate();
                        }
                        SnapTarget::Restore => st.restore_selected(),
                        SnapTarget::Delete => st.delete_selected(),
                        SnapTarget::Close => {
                            st.closed = true;
                            // SAFETY: Closes the Snapshot Manager window.
                            unsafe {
                                let _ = DestroyWindow(hwnd);
                            }
                            return LRESULT(0);
                        }
                        SnapTarget::SelectRow(_) => {}
                    }
                }
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_LBUTTONDBLCLK => {
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if let Some(hit) = st.hit_test(x_dip, y_dip)
                && let SnapTarget::SelectRow(id) = hit.target
            {
                st.selected_id = Some(id);
                st.restore_selected();
            }
            LRESULT(0)
        }
        WM_KEYDOWN => {
            let vk = (wparam.0 & 0xFFFF) as u16;
            if vk == VK_ESCAPE.0 {
                if st.creating {
                    st.creating = false;
                    st.sync_edits();
                    st.invalidate();
                } else {
                    st.closed = true;
                    // SAFETY: Closes Snapshot Manager on `Esc`.
                    unsafe {
                        let _ = DestroyWindow(hwnd);
                    }
                }
                return LRESULT(0);
            }
            if vk == VK_RETURN.0 && st.creating {
                st.commit_create();
                return LRESULT(0);
            }
            // SAFETY: Default key handling.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_CLOSE => {
            st.closed = true;
            // SAFETY: Destroys Snapshot Manager window.
            unsafe {
                let _ = DestroyWindow(hwnd);
            }
            LRESULT(0)
        }
        WM_DESTROY => {
            // SAFETY: Reclaims boxed `SnapshotsModalState`.
            unsafe {
                SetWindowLongPtrW(hwnd, GWLP_USERDATA, 0);
                drop(Box::from_raw(ptr));
            }
            LRESULT(0)
        }
        _ => {
            // SAFETY: Default message processing.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
    }
}

unsafe fn create_child_edit(parent: HWND, id: isize, placeholder: &str) -> HWND {
    // SAFETY: Standard hidden single-line Win32 `EDIT` control with cue banner placeholder.
    unsafe {
        let Ok(edit) = CreateWindowExW(
            WINDOW_EX_STYLE(0),
            w!("EDIT"),
            w!(""),
            WS_CHILD | WS_CLIPSIBLINGS | WINDOW_STYLE(ES_AUTOHSCROLL as u32),
            0,
            0,
            10,
            10,
            Some(parent),
            Some(windows::Win32::UI::WindowsAndMessaging::HMENU(
                id as *mut std::ffi::c_void,
            )),
            None,
            None,
        ) else {
            return HWND::default();
        };
        let cue = to_wide(placeholder);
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
    // SAFETY: Queries UTF-16 text from a valid child `EDIT` control.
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

fn set_window_text(hwnd: HWND, text: &str) {
    let wide = to_wide(text);
    // SAFETY: Valid NUL-terminated UTF-16 buffer.
    unsafe {
        let _ = SetWindowTextW(hwnd, PCWSTR(wide.as_ptr()));
    }
}

fn lparam_to_dip(lparam: LPARAM, scale: f32) -> (f32, f32) {
    let raw = lparam.0 as u32;
    let x = (raw & 0xFFFF) as i16 as f32;
    let y = ((raw >> 16) & 0xFFFF) as i16 as f32;
    (x / scale, y / scale)
}
