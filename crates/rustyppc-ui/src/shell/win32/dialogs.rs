//! Owned modal Win32 windows for the New Virtual Machine Wizard and Machine Settings.

use std::collections::VecDeque;
use std::sync::Once;

use rustyppc_ui::core::controller::{
    AppAction, AppController, DialogAnswer, Effect, FieldValue, SubWindow,
};
use rustyppc_ui::core::forms::{
    AppSettingsCategory, FieldId, SettingsCategory, StatusTone, WizardStep,
};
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
    EnableWindow, ReleaseCapture, SetCapture, TME_LEAVE, TRACKMOUSEEVENT, TrackMouseEvent,
    VK_ESCAPE,
};
use windows::Win32::UI::WindowsAndMessaging::{
    CREATESTRUCTW, CS_HREDRAW, CS_VREDRAW, CreateWindowExW, DefWindowProcW, DestroyWindow,
    DispatchMessageW, EN_CHANGE, EN_KILLFOCUS, EN_SETFOCUS, GWLP_USERDATA, GetClientRect,
    GetMessageW, GetWindowLongPtrW, GetWindowRect, IDC_ARROW, IDC_HAND, LoadCursorW, MSG,
    RegisterClassExW, SW_SHOWNORMAL, SWP_NOACTIVATE, SWP_NOZORDER, SetCursor, SetForegroundWindow,
    SetWindowLongPtrW, SetWindowPos, ShowWindow, TranslateMessage, WM_CLOSE, WM_COMMAND, WM_CREATE,
    WM_CTLCOLOREDIT, WM_CTLCOLORSTATIC, WM_DESTROY, WM_DPICHANGED, WM_ERASEBKGND, WM_KEYDOWN,
    WM_LBUTTONDOWN, WM_LBUTTONUP, WM_MOUSEMOVE, WM_MOUSEWHEEL, WM_PAINT, WM_PRINTCLIENT,
    WM_SETCURSOR, WM_SIZE, WNDCLASSEXW, WS_CAPTION, WS_CLIPCHILDREN, WS_POPUP, WS_SYSMENU,
    WS_THICKFRAME,
};
use windows::core::{PCWSTR, w};

use crate::shell::win32::effects::{reveal_path, show_alert};
use crate::shell::win32::file_dialog::{pick_folder, pick_open_file, pick_save_file};
use crate::shell::win32::form_view::{
    EditPool, FormFrame, FormHitTarget, ctrl_id_to_field, render_form_sections, show_popup_choices,
};
use crate::shell::win32::gfx::{D2dCanvas, RectF, TextAlign, TextStyle};
use crate::shell::win32::menu::to_wide;
use crate::shell::win32::theme::{WinPalette, apply_titlebar_dark_mode};

static REGISTER_ONCE: Once = Once::new();
const DIALOG_CLASS: PCWSTR = w!("RustyPPC.FormDialog");

const FOOTER_H: f32 = 54.0;
const WIZARD_HEADER_H: f32 = 52.0;
const SETTINGS_RAIL_W: f32 = 196.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DialogMode {
    Wizard,
    AppSettings,
    Settings,
    NewDisk,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum ChromeTarget {
    WizardBack,
    WizardNext,
    WizardFinish,
    WizardCancel,
    AppSettingsCategory(AppSettingsCategory),
    AppSettingsSave,
    AppSettingsCancel,
    SettingsCategory(SettingsCategory),
    SettingsSave,
    SettingsCancel,
    NewDiskCreate,
    NewDiskCancel,
    Form(FormHitTarget),
}

#[derive(Debug, Clone)]
struct ChromeHit {
    rect: RectF,
    target: ChromeTarget,
    enabled: bool,
}

struct ModalState {
    hwnd: HWND,
    mode: DialogMode,
    ctrl: *mut AppController,
    palette: WinPalette,
    canvas: D2dCanvas,
    edits: EditPool,
    edit_font: HFONT,
    edit_bg_brush: HBRUSH,
    edit_disabled_brush: HBRUSH,
    scroll_y: f32,
    form_frame: FormFrame,
    chrome_hits: Vec<ChromeHit>,
    hovered: Option<ChromeTarget>,
    pressed: Option<ChromeTarget>,
    mouse_x: f32,
    mouse_y: f32,
    tracking_mouse: bool,
    closed: bool,
}

impl ModalState {
    fn ctrl(&self) -> &AppController {
        // SAFETY: `ctrl` lives for the entire synchronous modal loop while `owner` is disabled.
        unsafe { &*self.ctrl }
    }

    fn ctrl_mut(&mut self) -> &mut AppController {
        // SAFETY: Single-threaded UI access; `owner` is disabled during the modal loop.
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
        // SAFETY: Requests repaint of the modal client area.
        unsafe {
            let _ = InvalidateRect(Some(self.hwnd), None, false);
        }
    }

    fn rebuild_font(&mut self, dpi: f32) {
        if !self.edit_font.0.is_null() {
            // SAFETY: Frees previous GDI font handle.
            unsafe {
                let _ = DeleteObject(self.edit_font.into());
            }
        }
        let height = -((13.0 * dpi / 96.0).round() as i32);
        // SAFETY: Standard ClearType `Segoe UI` GDI font for child `EDIT` controls.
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
        self.edits.apply_font(self.edit_font);
    }

    fn hit_test(&self, x: f32, y: f32) -> Option<ChromeHit> {
        if let Some(ch) = self
            .chrome_hits
            .iter()
            .rev()
            .find(|h| h.rect.contains(x, y))
        {
            return Some(ch.clone());
        }
        self.form_frame.hit_test(x, y).map(|fh| ChromeHit {
            rect: fh.rect,
            target: ChromeTarget::Form(fh.target.clone()),
            enabled: fh.enabled,
        })
    }

    fn dispatch(&mut self, action: AppAction) {
        let initial = self.ctrl_mut().apply(action);
        let mut queue = VecDeque::from(initial);
        while let Some(effect) = queue.pop_front() {
            match effect {
                Effect::PickFile {
                    id,
                    title,
                    initial_dir,
                    filter_name,
                    extensions,
                } => {
                    let picked = pick_open_file(
                        self.hwnd,
                        &title,
                        initial_dir.as_deref(),
                        filter_name,
                        extensions,
                    );
                    let next = self
                        .ctrl_mut()
                        .apply(AppAction::DialogResult(id, DialogAnswer::Path(picked)));
                    queue.extend(next);
                }
                Effect::PickFolder {
                    id,
                    title,
                    initial_dir,
                } => {
                    let picked = pick_folder(self.hwnd, &title, initial_dir.as_deref());
                    let next = self
                        .ctrl_mut()
                        .apply(AppAction::DialogResult(id, DialogAnswer::Path(picked)));
                    queue.extend(next);
                }
                Effect::SaveFile {
                    id,
                    title,
                    default_name,
                    filter_name,
                    extensions,
                } => {
                    let picked =
                        pick_save_file(self.hwnd, &title, &default_name, filter_name, extensions);
                    let next = self
                        .ctrl_mut()
                        .apply(AppAction::DialogResult(id, DialogAnswer::Path(picked)));
                    queue.extend(next);
                }
                Effect::RevealPath(path) => reveal_path(self.hwnd, &path),
                Effect::Alert {
                    title,
                    body,
                    is_error,
                } => show_alert(self.hwnd, &title, &body, is_error),
                Effect::OpenSubWindow(SubWindow::NewDiskDialog) => {
                    let owner = self.hwnd;
                    let palette = self.palette;
                    run_new_disk_modal(owner, self.ctrl_mut(), palette);
                }
                Effect::CloseSubWindow(SubWindow::NewMachineWizard)
                    if self.mode == DialogMode::Wizard =>
                {
                    self.closed = true;
                }
                Effect::CloseSubWindow(SubWindow::AppSettings)
                    if self.mode == DialogMode::AppSettings =>
                {
                    self.closed = true;
                }
                Effect::CloseSubWindow(SubWindow::MachineSettings)
                    if self.mode == DialogMode::Settings =>
                {
                    self.closed = true;
                }
                Effect::CloseSubWindow(SubWindow::NewDiskDialog)
                    if self.mode == DialogMode::NewDisk =>
                {
                    self.closed = true;
                }
                _ => {}
            }
        }
        self.invalidate();
    }

    fn paint(&mut self, hdc: HDC) {
        let (w_px, h_px) = self.client_size_px();
        if w_px == 0 || h_px == 0 {
            return;
        }
        if !self
            .canvas
            .begin_draw(hdc, w_px, h_px, self.palette.bg_canvas)
        {
            return;
        }
        let scale = self.dpi_scale();
        let w = (w_px as f32) / scale;
        let h = (h_px as f32) / scale;
        self.chrome_hits.clear();

        let hovered_form = match &self.hovered {
            Some(ChromeTarget::Form(t)) => Some(t.clone()),
            _ => None,
        };
        let pressed_form = match &self.pressed {
            Some(ChromeTarget::Form(t)) => Some(t.clone()),
            _ => None,
        };

        match self.mode {
            DialogMode::Wizard => {
                self.render_wizard(w, h, hovered_form.as_ref(), pressed_form.as_ref());
            }
            DialogMode::AppSettings => {
                self.render_app_settings(w, h, hovered_form.as_ref(), pressed_form.as_ref());
            }
            DialogMode::Settings => {
                self.render_settings(w, h, hovered_form.as_ref(), pressed_form.as_ref());
            }
            DialogMode::NewDisk => {
                self.render_new_disk(w, h, hovered_form.as_ref(), pressed_form.as_ref());
            }
        }

        self.canvas.end_draw();

        // Clamp scroll offset to actual rendered content height.
        let max_scroll = (self.form_frame.content_height - self.form_frame.viewport.h).max(0.0);
        if self.scroll_y > max_scroll {
            self.scroll_y = max_scroll;
        }
    }

    fn render_wizard(
        &mut self,
        w: f32,
        h: f32,
        hovered_form: Option<&FormHitTarget>,
        pressed_form: Option<&FormHitTarget>,
    ) {
        let step = self.ctrl().wizard_step().unwrap_or(WizardStep::Machine);
        let sections = self.ctrl().wizard_sections();
        let validation = self.ctrl().wizard_validation();

        // 1. Step header bar.
        let header = RectF::new(0.0, 0.0, w, WIZARD_HEADER_H);
        self.canvas.fill_rect(header, self.palette.bg_sidebar.d2d());
        self.canvas.draw_line(
            0.0,
            header.bottom() - 0.5,
            w,
            header.bottom() - 0.5,
            1.0,
            self.palette.border.d2d(),
        );

        let cur_idx = WizardStep::ALL.iter().position(|&s| s == step).unwrap_or(0);
        let slot_w = (w - 32.0) / (WizardStep::ALL.len() as f32);
        for (i, &s) in WizardStep::ALL.iter().enumerate() {
            let rx = 16.0 + (i as f32) * slot_w;
            let active = i == cur_idx;
            let completed = i < cur_idx;
            let cx = rx + 14.0;
            let cy = header.h * 0.5;

            if active || completed {
                self.canvas
                    .fill_circle(cx, cy, 10.0, self.palette.accent.d2d());
                let badge = if completed {
                    "\u{E73E}".to_owned()
                } else {
                    (i + 1).to_string()
                };
                self.canvas.draw_text(
                    &badge,
                    RectF::new(cx - 10.0, cy - 10.0, 20.0, 20.0),
                    if completed {
                        TextStyle::IconSmall
                    } else {
                        TextStyle::Caption
                    },
                    TextAlign::Center,
                    true,
                    self.palette.accent_text.d2d(),
                );
            } else {
                self.canvas
                    .fill_circle(cx, cy, 10.0, self.palette.bg_control.d2d());
                self.canvas.draw_text(
                    &(i + 1).to_string(),
                    RectF::new(cx - 10.0, cy - 10.0, 20.0, 20.0),
                    TextStyle::Caption,
                    TextAlign::Center,
                    true,
                    self.palette.text_muted.d2d(),
                );
            }

            let label = s.label().split_once(". ").map_or(s.label(), |(_, r)| r);
            self.canvas.draw_text(
                label,
                RectF::new(cx + 16.0, 0.0, (slot_w - 34.0).max(20.0), header.h),
                if active {
                    TextStyle::BodyMedium
                } else {
                    TextStyle::Body
                },
                TextAlign::Left,
                true,
                if active {
                    self.palette.text_primary.d2d()
                } else if completed {
                    self.palette.text_secondary.d2d()
                } else {
                    self.palette.text_muted.d2d()
                },
            );
        }

        // 2. Scrollable form body.
        let viewport = RectF::new(
            0.0,
            WIZARD_HEADER_H,
            w,
            (h - WIZARD_HEADER_H - FOOTER_H).max(0.0),
        );
        self.form_frame = render_form_sections(
            &self.canvas,
            &self.palette,
            &sections,
            viewport,
            self.scroll_y,
            hovered_form,
            pressed_form,
            &self.edits,
        );

        // 3. Footer bar with live validation + Cancel / Back / Next or Create.
        let footer = RectF::new(0.0, (h - FOOTER_H).max(WIZARD_HEADER_H), w, FOOTER_H);
        self.canvas.fill_rect(footer, self.palette.bg_sidebar.d2d());
        self.canvas.draw_line(
            0.0,
            footer.y + 0.5,
            w,
            footer.y + 0.5,
            1.0,
            self.palette.border.d2d(),
        );

        let btn_h = 30.0;
        let btn_y = footer.y + (footer.h - btn_h) * 0.5;
        let can_submit = validation.as_ref().is_none_or(|v| v.can_submit);

        let mut right = w - 16.0;
        if step.next().is_none() {
            let create_rect = RectF::new(right - 96.0, btn_y, 96.0, btn_h);
            self.draw_footer_button(
                create_rect,
                "Create",
                ChromeTarget::WizardFinish,
                true,
                can_submit,
            );
            right -= 104.0;
        } else {
            let next_rect = RectF::new(right - 88.0, btn_y, 88.0, btn_h);
            self.draw_footer_button(next_rect, "Next", ChromeTarget::WizardNext, true, true);
            right -= 96.0;
        }

        let back_rect = RectF::new(right - 82.0, btn_y, 82.0, btn_h);
        self.draw_footer_button(
            back_rect,
            "Back",
            ChromeTarget::WizardBack,
            false,
            step.prev().is_some(),
        );
        right -= 90.0;

        let cancel_rect = RectF::new(right - 82.0, btn_y, 82.0, btn_h);
        self.draw_footer_button(
            cancel_rect,
            "Cancel",
            ChromeTarget::WizardCancel,
            false,
            true,
        );
        right -= 94.0;

        if let Some(val) = validation {
            self.draw_validation_status(footer, right, val.tone, &val.message);
        }
    }

    fn render_app_settings(
        &mut self,
        w: f32,
        h: f32,
        hovered_form: Option<&FormHitTarget>,
        pressed_form: Option<&FormHitTarget>,
    ) {
        let active_cat = self
            .ctrl()
            .app_settings_category()
            .unwrap_or(AppSettingsCategory::General);
        let sections = self.ctrl().app_settings_sections();
        let validation = self.ctrl().app_settings_validation();
        let body_h = (h - FOOTER_H).max(0.0);

        // 1. Left category navigation rail.
        let rail = RectF::new(0.0, 0.0, SETTINGS_RAIL_W, body_h);
        self.canvas.fill_rect(rail, self.palette.bg_sidebar.d2d());
        self.canvas.draw_line(
            rail.right() - 0.5,
            0.0,
            rail.right() - 0.5,
            body_h,
            1.0,
            self.palette.border.d2d(),
        );

        let mut ry = 12.0;
        for &cat in &AppSettingsCategory::ALL {
            let row = RectF::new(8.0, ry, SETTINGS_RAIL_W - 17.0, 34.0);
            let target = ChromeTarget::AppSettingsCategory(cat);
            let selected = cat == active_cat;
            let hot = self.hovered.as_ref() == Some(&target);

            if selected {
                self.canvas
                    .fill_rounded_rect(row, 5.0, self.palette.bg_selected.d2d());
                self.canvas.fill_rounded_rect(
                    RectF::new(row.x + 1.0, row.y + 8.0, 3.0, 18.0),
                    1.5,
                    self.palette.accent.d2d(),
                );
            } else if hot {
                self.canvas
                    .fill_rounded_rect(row, 5.0, self.palette.bg_hover.d2d());
            }

            self.canvas.draw_text(
                app_category_icon(cat),
                RectF::new(row.x + 10.0, row.y, 20.0, row.h),
                TextStyle::Icon,
                TextAlign::Center,
                true,
                if selected {
                    self.palette.accent.d2d()
                } else {
                    self.palette.text_secondary.d2d()
                },
            );
            self.canvas.draw_text(
                cat.label(),
                RectF::new(row.x + 36.0, row.y, (row.w - 42.0).max(20.0), row.h),
                if selected {
                    TextStyle::BodyMedium
                } else {
                    TextStyle::Body
                },
                TextAlign::Left,
                true,
                if selected {
                    self.palette.text_primary.d2d()
                } else {
                    self.palette.text_secondary.d2d()
                },
            );

            self.chrome_hits.push(ChromeHit {
                rect: row,
                target,
                enabled: true,
            });
            ry += 38.0;
        }

        // 2. Right scrollable form pane.
        let right_x = SETTINGS_RAIL_W;
        let right_w = (w - SETTINGS_RAIL_W).max(0.0);
        let viewport = RectF::new(right_x, 0.0, right_w, body_h);
        self.form_frame = render_form_sections(
            &self.canvas,
            &self.palette,
            &sections,
            viewport,
            self.scroll_y,
            hovered_form,
            pressed_form,
            &self.edits,
        );

        // 3. Footer bar with Cancel / Save.
        let footer = RectF::new(0.0, body_h, w, FOOTER_H);
        self.canvas.fill_rect(footer, self.palette.bg_sidebar.d2d());
        self.canvas.draw_line(
            0.0,
            footer.y + 0.5,
            w,
            footer.y + 0.5,
            1.0,
            self.palette.border.d2d(),
        );

        let btn_h = 30.0;
        let btn_y = footer.y + (footer.h - btn_h) * 0.5;
        let can_submit = validation.as_ref().is_none_or(|v| v.can_submit);
        let save_rect = RectF::new(w - 104.0, btn_y, 88.0, btn_h);
        self.draw_footer_button(
            save_rect,
            "Save",
            ChromeTarget::AppSettingsSave,
            true,
            can_submit,
        );
        let cancel_rect = RectF::new(w - 196.0, btn_y, 84.0, btn_h);
        self.draw_footer_button(
            cancel_rect,
            "Cancel",
            ChromeTarget::AppSettingsCancel,
            false,
            true,
        );
        if let Some(val) = validation {
            self.draw_validation_status(footer, w - 208.0, val.tone, &val.message);
        }
    }

    fn render_settings(
        &mut self,
        w: f32,
        h: f32,
        hovered_form: Option<&FormHitTarget>,
        pressed_form: Option<&FormHitTarget>,
    ) {
        let active_cat = self
            .ctrl()
            .settings_category()
            .unwrap_or(SettingsCategory::General);
        let is_live = self.ctrl().settings_is_live();
        let sections = self.ctrl().settings_sections();
        let validation = self.ctrl().settings_validation();

        let body_h = (h - FOOTER_H).max(0.0);

        // 1. Left category navigation rail.
        let rail = RectF::new(0.0, 0.0, SETTINGS_RAIL_W, body_h);
        self.canvas.fill_rect(rail, self.palette.bg_sidebar.d2d());
        self.canvas.draw_line(
            rail.right() - 0.5,
            0.0,
            rail.right() - 0.5,
            body_h,
            1.0,
            self.palette.border.d2d(),
        );

        let mut ry = 12.0;
        for &cat in &SettingsCategory::ALL {
            let row = RectF::new(8.0, ry, SETTINGS_RAIL_W - 17.0, 34.0);
            let target = ChromeTarget::SettingsCategory(cat);
            let selected = cat == active_cat;
            let hot = self.hovered.as_ref() == Some(&target);

            if selected {
                self.canvas
                    .fill_rounded_rect(row, 5.0, self.palette.bg_selected.d2d());
                self.canvas.fill_rounded_rect(
                    RectF::new(row.x + 1.0, row.y + 8.0, 3.0, 18.0),
                    1.5,
                    self.palette.accent.d2d(),
                );
            } else if hot {
                self.canvas
                    .fill_rounded_rect(row, 5.0, self.palette.bg_hover.d2d());
            }

            self.canvas.draw_text(
                category_icon(cat),
                RectF::new(row.x + 10.0, row.y, 20.0, row.h),
                TextStyle::Icon,
                TextAlign::Center,
                true,
                if selected {
                    self.palette.accent.d2d()
                } else {
                    self.palette.text_secondary.d2d()
                },
            );
            self.canvas.draw_text(
                cat.label(),
                RectF::new(row.x + 36.0, row.y, (row.w - 42.0).max(20.0), row.h),
                if selected {
                    TextStyle::BodyMedium
                } else {
                    TextStyle::Body
                },
                TextAlign::Left,
                true,
                if selected {
                    self.palette.text_primary.d2d()
                } else {
                    self.palette.text_secondary.d2d()
                },
            );

            self.chrome_hits.push(ChromeHit {
                rect: row,
                target,
                enabled: true,
            });
            ry += 38.0;
        }

        // 2. Right pane (optional live-VM notice + scrollable form).
        let right_x = SETTINGS_RAIL_W;
        let right_w = (w - SETTINGS_RAIL_W).max(0.0);
        let mut form_top = 0.0;

        if is_live {
            let banner = RectF::new(right_x, 0.0, right_w, 34.0);
            self.canvas
                .fill_rect(banner, self.palette.paused.d2d_alpha(0.12));
            self.canvas.draw_line(
                right_x,
                banner.bottom() - 0.5,
                w,
                banner.bottom() - 0.5,
                1.0,
                self.palette.border.d2d(),
            );
            self.canvas.fill_circle(
                right_x + 20.0,
                banner.h * 0.5,
                3.5,
                self.palette.paused.d2d(),
            );
            self.canvas.draw_text(
                "VM is powered on — hardware settings are read-only until powered off.",
                RectF::new(right_x + 30.0, 0.0, (right_w - 40.0).max(40.0), banner.h),
                TextStyle::Caption,
                TextAlign::Left,
                true,
                self.palette.text_primary.d2d(),
            );
            form_top = banner.h;
        }

        let viewport = RectF::new(right_x, form_top, right_w, (body_h - form_top).max(0.0));
        self.form_frame = render_form_sections(
            &self.canvas,
            &self.palette,
            &sections,
            viewport,
            self.scroll_y,
            hovered_form,
            pressed_form,
            &self.edits,
        );

        // 3. Footer bar with live validation + Cancel / Save.
        let footer = RectF::new(0.0, body_h, w, FOOTER_H);
        self.canvas.fill_rect(footer, self.palette.bg_sidebar.d2d());
        self.canvas.draw_line(
            0.0,
            footer.y + 0.5,
            w,
            footer.y + 0.5,
            1.0,
            self.palette.border.d2d(),
        );

        let btn_h = 30.0;
        let btn_y = footer.y + (footer.h - btn_h) * 0.5;
        let can_submit = validation.as_ref().is_none_or(|v| v.can_submit);

        let save_rect = RectF::new(w - 104.0, btn_y, 88.0, btn_h);
        self.draw_footer_button(
            save_rect,
            "Save",
            ChromeTarget::SettingsSave,
            true,
            can_submit,
        );

        let cancel_rect = RectF::new(w - 196.0, btn_y, 84.0, btn_h);
        self.draw_footer_button(
            cancel_rect,
            "Cancel",
            ChromeTarget::SettingsCancel,
            false,
            true,
        );

        if let Some(val) = validation {
            self.draw_validation_status(footer, w - 208.0, val.tone, &val.message);
        }
    }

    fn render_new_disk(
        &mut self,
        w: f32,
        h: f32,
        hovered_form: Option<&FormHitTarget>,
        pressed_form: Option<&FormHitTarget>,
    ) {
        let sections = self.ctrl().new_disk_sections();
        let validation = self.ctrl().new_disk_validation();
        let body_h = (h - FOOTER_H).max(80.0);

        let form_vp = RectF::new(0.0, 0.0, w, body_h);
        self.form_frame = render_form_sections(
            &self.canvas,
            &self.palette,
            &sections,
            form_vp,
            self.scroll_y,
            hovered_form,
            pressed_form,
            &self.edits,
        );

        let footer = RectF::new(0.0, body_h, w, FOOTER_H);
        self.canvas.fill_rect(footer, self.palette.bg_sidebar.d2d());
        self.canvas.draw_line(
            0.0,
            footer.y + 0.5,
            w,
            footer.y + 0.5,
            1.0,
            self.palette.border.d2d(),
        );

        let btn_h = 30.0;
        let btn_y = footer.y + (footer.h - btn_h) * 0.5;
        let can_submit = validation.as_ref().is_none_or(|v| v.can_submit);

        let create_rect = RectF::new(w - 104.0, btn_y, 88.0, btn_h);
        self.draw_footer_button(
            create_rect,
            "Create",
            ChromeTarget::NewDiskCreate,
            true,
            can_submit,
        );

        let cancel_rect = RectF::new(w - 196.0, btn_y, 84.0, btn_h);
        self.draw_footer_button(
            cancel_rect,
            "Cancel",
            ChromeTarget::NewDiskCancel,
            false,
            true,
        );

        if let Some(val) = validation {
            self.draw_validation_status(footer, w - 208.0, val.tone, &val.message);
        }
    }

    fn draw_footer_button(
        &mut self,
        rect: RectF,
        label: &str,
        target: ChromeTarget,
        primary: bool,
        enabled: bool,
    ) {
        let hot = enabled && self.hovered.as_ref() == Some(&target);
        let down = enabled && self.pressed.as_ref() == Some(&target);
        let (bg, border, fg) = if !enabled {
            (
                self.palette.bg_control,
                Some(self.palette.border),
                self.palette.text_muted,
            )
        } else if primary {
            let b = if down {
                self.palette.accent_pressed
            } else if hot {
                self.palette.accent_hover
            } else {
                self.palette.accent
            };
            (b, None, self.palette.accent_text)
        } else {
            let b = if down {
                self.palette.bg_pressed
            } else if hot {
                self.palette.bg_hover
            } else {
                self.palette.bg_control
            };
            (
                b,
                Some(self.palette.border_strong),
                self.palette.text_primary,
            )
        };
        self.canvas.fill_rounded_rect(rect, 4.0, bg.d2d());
        if let Some(b) = border {
            self.canvas.stroke_rounded_rect(rect, 4.0, 1.0, b.d2d());
        }
        self.canvas.draw_text(
            label,
            rect,
            TextStyle::BodyMedium,
            TextAlign::Center,
            true,
            fg.d2d(),
        );
        self.chrome_hits.push(ChromeHit {
            rect,
            target,
            enabled,
        });
    }

    fn draw_validation_status(&self, footer: RectF, max_x: f32, tone: StatusTone, msg: &str) {
        let dot_c = match tone {
            StatusTone::Ok => self.palette.running,
            StatusTone::Warn => self.palette.paused,
            StatusTone::Error => self.palette.faulted,
            StatusTone::Neutral => self.palette.text_secondary,
        };
        let x = 16.0;
        self.canvas
            .fill_circle(x + 4.0, footer.y + footer.h * 0.5, 3.5, dot_c.d2d());
        self.canvas.draw_text(
            msg,
            RectF::new(x + 14.0, footer.y, (max_x - x - 18.0).max(40.0), footer.h),
            TextStyle::Caption,
            TextAlign::Left,
            true,
            if tone == StatusTone::Error {
                self.palette.faulted.d2d()
            } else {
                self.palette.text_secondary.d2d()
            },
        );
    }

    fn activate_target(&mut self, hit: ChromeHit) {
        match hit.target {
            ChromeTarget::WizardBack => {
                self.scroll_y = 0.0;
                self.dispatch(AppAction::WizardBack);
            }
            ChromeTarget::WizardNext => {
                self.scroll_y = 0.0;
                self.dispatch(AppAction::WizardNext);
            }
            ChromeTarget::WizardFinish => self.dispatch(AppAction::WizardFinish),
            ChromeTarget::WizardCancel => self.dispatch(AppAction::WizardCancel),
            ChromeTarget::AppSettingsCategory(cat) => {
                self.scroll_y = 0.0;
                self.dispatch(AppAction::AppSettingsSelectCategory(cat));
            }
            ChromeTarget::AppSettingsSave => self.dispatch(AppAction::AppSettingsSave),
            ChromeTarget::AppSettingsCancel => self.dispatch(AppAction::AppSettingsCancel),
            ChromeTarget::SettingsCategory(cat) => {
                self.scroll_y = 0.0;
                self.dispatch(AppAction::SettingsSelectCategory(cat));
            }
            ChromeTarget::SettingsSave => self.dispatch(AppAction::SettingsSave),
            ChromeTarget::SettingsCancel => self.dispatch(AppAction::SettingsCancel),
            ChromeTarget::NewDiskCreate => self.dispatch(AppAction::NewDiskCreate),
            ChromeTarget::NewDiskCancel => self.dispatch(AppAction::NewDiskCancel),
            ChromeTarget::Form(ft) => match ft {
                FormHitTarget::Checkbox { id, checked } => {
                    let act = self.field_changed_action(id, FieldValue::Bool(!checked));
                    self.dispatch(act);
                }
                FormHitTarget::Browse(id) => {
                    let act = match self.mode {
                        DialogMode::Wizard => AppAction::WizardBrowseRom,
                        DialogMode::AppSettings => AppAction::AppSettingsBrowseField(id),
                        DialogMode::Settings => AppAction::SettingsBrowseField(id),
                        DialogMode::NewDisk => AppAction::NewDiskBrowsePath,
                    };
                    self.dispatch(act);
                }
                FormHitTarget::FieldAction(act_id) => {
                    let act = match self.mode {
                        DialogMode::AppSettings => AppAction::AppSettingsFieldAction(act_id),
                        _ => AppAction::SettingsFieldAction(act_id),
                    };
                    self.dispatch(act);
                }
                FormHitTarget::Select {
                    id,
                    options,
                    selected,
                } => {
                    let labels: Vec<String> = options
                        .iter()
                        .map(|o| match &o.subtitle {
                            Some(sub) => format!("{} — {sub}", o.label),
                            None => o.label.clone(),
                        })
                        .collect();
                    if let Some(idx) = show_popup_choices(
                        self.hwnd,
                        hit.rect,
                        self.dpi_scale(),
                        &labels,
                        Some(selected),
                    ) {
                        let act = self.field_changed_action(id, FieldValue::Index(idx));
                        self.dispatch(act);
                    }
                }
                FormHitTarget::DimmSlot {
                    id,
                    slot,
                    current_mib,
                    allowed_mib,
                } => {
                    let labels: Vec<String> = allowed_mib
                        .iter()
                        .map(|&m| {
                            if m == 0 {
                                "Empty".to_owned()
                            } else {
                                format!("{m} MiB")
                            }
                        })
                        .collect();
                    let checked = allowed_mib.iter().position(|&m| m == current_mib);
                    if let Some(idx) =
                        show_popup_choices(self.hwnd, hit.rect, self.dpi_scale(), &labels, checked)
                        && let Some(&mib) = allowed_mib.get(idx)
                    {
                        let act = self.field_changed_action(id, FieldValue::DimmSlot { slot, mib });
                        self.dispatch(act);
                    }
                }
            },
        }
    }

    fn field_changed_action(&self, id: FieldId, val: FieldValue) -> AppAction {
        match self.mode {
            DialogMode::Wizard => AppAction::WizardFieldChanged(id, val),
            DialogMode::AppSettings => AppAction::AppSettingsFieldChanged(id, val),
            DialogMode::Settings => AppAction::SettingsFieldChanged(id, val),
            DialogMode::NewDisk => AppAction::NewDiskFieldChanged(id, val),
        }
    }
}

impl Drop for ModalState {
    fn drop(&mut self) {
        // SAFETY: Frees GDI objects owned by this modal dialog.
        unsafe {
            if !self.edit_font.0.is_null() {
                let _ = DeleteObject(self.edit_font.into());
            }
            if !self.edit_bg_brush.0.is_null() {
                let _ = DeleteObject(self.edit_bg_brush.into());
            }
            if !self.edit_disabled_brush.0.is_null() {
                let _ = DeleteObject(self.edit_disabled_brush.into());
            }
        }
    }
}

struct ModalInit {
    mode: DialogMode,
    ctrl: *mut AppController,
    palette: WinPalette,
}

/// Runs the owned modal `New Virtual Machine` wizard window until created or canceled.
pub fn run_wizard_modal(owner: HWND, ctrl: &mut AppController, palette: WinPalette) {
    run_modal(
        owner,
        DialogMode::Wizard,
        "New Virtual Machine",
        680.0,
        510.0,
        ctrl,
        palette,
    );
}

/// Runs the owned modal global `Settings` window until saved or canceled.
pub fn run_app_settings_modal(owner: HWND, ctrl: &mut AppController, palette: WinPalette) {
    run_modal(
        owner,
        DialogMode::AppSettings,
        "Settings",
        740.0,
        540.0,
        ctrl,
        palette,
    );
}

/// Runs the owned modal `VM Settings` window until saved or canceled.
pub fn run_settings_modal(owner: HWND, ctrl: &mut AppController, palette: WinPalette) {
    let title = ctrl.settings_vm_name().map_or_else(
        || "VM Settings".to_owned(),
        |n| format!("VM Settings — {n}"),
    );
    run_modal(
        owner,
        DialogMode::Settings,
        &title,
        780.0,
        560.0,
        ctrl,
        palette,
    );
}

/// Runs the owned modal `New Disk Image` window until created or canceled.
pub fn run_new_disk_modal(owner: HWND, ctrl: &mut AppController, palette: WinPalette) {
    run_modal(
        owner,
        DialogMode::NewDisk,
        "New Disk Image",
        540.0,
        280.0,
        ctrl,
        palette,
    );
}

fn run_modal(
    owner: HWND,
    mode: DialogMode,
    title: &str,
    width_dip: f32,
    height_dip: f32,
    ctrl: &mut AppController,
    palette: WinPalette,
) {
    // SAFETY: Registers the shared dialog class once and runs a standard Win32 owned modal loop.
    unsafe {
        let Ok(hinstance) = GetModuleHandleW(None) else {
            return;
        };
        REGISTER_ONCE.call_once(|| {
            let wc = WNDCLASSEXW {
                cbSize: std::mem::size_of::<WNDCLASSEXW>() as u32,
                style: CS_HREDRAW | CS_VREDRAW,
                lpfnWndProc: Some(dialog_wnd_proc),
                hInstance: hinstance.into(),
                hCursor: LoadCursorW(None, IDC_ARROW).unwrap_or_default(),
                lpszClassName: DIALOG_CLASS,
                ..Default::default()
            };
            let _ = RegisterClassExW(&raw const wc);
        });

        let dpi = GetDpiForWindow(owner).max(96) as f32;
        let scale = dpi / 96.0;
        let w = (width_dip * scale).round() as i32;
        let h = (height_dip * scale).round() as i32;

        let mut owner_rc = RECT::default();
        let _ = GetWindowRect(owner, &raw mut owner_rc);
        let x = owner_rc.left + ((owner_rc.right - owner_rc.left) - w) / 2;
        let y = owner_rc.top + ((owner_rc.bottom - owner_rc.top) - h) / 2;

        let title_w = to_wide(title);
        let mut init_box = Box::new(ModalInit {
            mode,
            ctrl: std::ptr::from_mut(ctrl),
            palette,
        });
        let init_ptr = (&raw mut *init_box).cast::<std::ffi::c_void>();

        let Ok(dlg) = CreateWindowExW(
            Default::default(),
            DIALOG_CLASS,
            PCWSTR(title_w.as_ptr()),
            WS_POPUP | WS_CAPTION | WS_SYSMENU | WS_THICKFRAME | WS_CLIPCHILDREN,
            x.max(16),
            y.max(16),
            w,
            h,
            Some(owner),
            None,
            Some(hinstance.into()),
            Some(init_ptr),
        ) else {
            return;
        };
        std::mem::forget(init_box);

        let _ = EnableWindow(owner, false);
        let _ = ShowWindow(dlg, SW_SHOWNORMAL);

        let mut msg = MSG::default();
        loop {
            let state_ptr = GetWindowLongPtrW(dlg, GWLP_USERDATA) as *const ModalState;
            if state_ptr.is_null() || (*state_ptr).closed {
                break;
            }
            if !GetMessageW(&raw mut msg, None, 0, 0).as_bool() {
                break;
            }
            let _ = TranslateMessage(&raw const msg);
            DispatchMessageW(&raw const msg);
        }

        let _ = EnableWindow(owner, true);
        let _ = SetForegroundWindow(owner);
        let _ = DestroyWindow(dlg);
    }
}

unsafe extern "system" fn dialog_wnd_proc(
    hwnd: HWND,
    msg: u32,
    wparam: WPARAM,
    lparam: LPARAM,
) -> LRESULT {
    if msg == WM_CREATE {
        // SAFETY: `lparam` points to `CREATESTRUCTW` whose `lpCreateParams` is `ModalInit`.
        unsafe {
            let cs = &*(lparam.0 as *const CREATESTRUCTW);
            let init = Box::from_raw(cs.lpCreateParams.cast::<ModalInit>());
            let dpi = GetDpiForWindow(hwnd).max(96) as f32;
            apply_titlebar_dark_mode(hwnd, init.palette.is_dark);

            let Ok(canvas) = D2dCanvas::new(hwnd, dpi) else {
                return LRESULT(-1);
            };
            let edit_bg_brush = CreateSolidBrush(init.palette.bg_input.colorref());
            let edit_disabled_brush = CreateSolidBrush(init.palette.bg_control.colorref());
            let mut state = Box::new(ModalState {
                hwnd,
                mode: init.mode,
                ctrl: init.ctrl,
                palette: init.palette,
                canvas,
                edits: EditPool::default(),
                edit_font: HFONT::default(),
                edit_bg_brush,
                edit_disabled_brush,
                scroll_y: 0.0,
                form_frame: FormFrame::default(),
                chrome_hits: Vec::new(),
                hovered: None,
                pressed: None,
                mouse_x: 0.0,
                mouse_y: 0.0,
                tracking_mouse: false,
                closed: false,
            });
            state.rebuild_font(dpi);
            SetWindowLongPtrW(hwnd, GWLP_USERDATA, Box::into_raw(state) as isize);
        }
        return LRESULT(0);
    }

    // SAFETY: Retrieves live `ModalState` pointer until `WM_DESTROY`.
    let state_ptr = unsafe { GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut ModalState };
    if state_ptr.is_null() {
        // SAFETY: Default proc before `WM_CREATE` or after `WM_DESTROY`.
        return unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) };
    }
    // SAFETY: Single-threaded UI access.
    let st = unsafe { &mut *state_ptr };

    match msg {
        WM_ERASEBKGND => LRESULT(1),
        WM_PAINT => {
            // SAFETY: Standard `BeginPaint`/`EndPaint` bracketing Direct2D rendering.
            unsafe {
                let mut ps = Default::default();
                let hdc = BeginPaint(hwnd, &raw mut ps);
                st.paint(hdc);
                let _ = EndPaint(hwnd, &raw const ps);
            }
            let scale = st.dpi_scale();
            let font = st.edit_font;
            st.edits.sync(hwnd, &st.form_frame, scale, font);
            LRESULT(0)
        }
        WM_PRINTCLIENT => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            st.paint(hdc);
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
            st.edits.invalidate_all();
            st.invalidate();
            LRESULT(0)
        }
        WM_CTLCOLOREDIT => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            // SAFETY: Fluent colors for enabled child `EDIT` controls.
            unsafe {
                SetTextColor(hdc, st.palette.text_primary.colorref());
                SetBkColor(hdc, st.palette.bg_input.colorref());
            }
            LRESULT(st.edit_bg_brush.0 as isize)
        }
        WM_CTLCOLORSTATIC => {
            let hdc = HDC(wparam.0 as *mut std::ffi::c_void);
            // SAFETY: Fluent colors for read-only / disabled child `EDIT` controls.
            unsafe {
                SetTextColor(hdc, st.palette.text_muted.colorref());
                SetBkColor(hdc, st.palette.bg_control.colorref());
            }
            LRESULT(st.edit_disabled_brush.0 as isize)
        }
        WM_COMMAND => {
            let ctrl_id = (wparam.0 & 0xFFFF) as u32;
            let notif = ((wparam.0 >> 16) & 0xFFFF) as u32;
            if let Some(field_id) = ctrl_id_to_field(ctrl_id) {
                match notif {
                    EN_CHANGE if !st.edits.is_suppressed() => {
                        let text = st.edits.read_text(field_id);
                        st.edits.record_user_text(field_id, text.clone());
                        let val = match field_id {
                            FieldId::SerialATcpPort
                            | FieldId::GdbPort
                            | FieldId::AppSwitchPrefixLen
                            | FieldId::NewDiskSizeMib => {
                                if let Ok(n) = text.trim().parse::<u32>() {
                                    FieldValue::Uint(n)
                                } else {
                                    return LRESULT(0);
                                }
                            }
                            _ => FieldValue::Text(text),
                        };
                        let act = st.field_changed_action(field_id, val);
                        st.dispatch(act);
                    }
                    EN_SETFOCUS => {
                        st.edits.set_focused(Some(field_id));
                        st.invalidate();
                    }
                    EN_KILLFOCUS if st.edits.is_focused(field_id) => {
                        st.edits.set_focused(None);
                        st.invalidate();
                    }
                    _ => {}
                }
                return LRESULT(0);
            }
            // SAFETY: Default command handling.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_MOUSEWHEEL => {
            let delta = ((wparam.0 >> 16) as u16 as i16) as f32;
            let max_scroll = (st.form_frame.content_height - st.form_frame.viewport.h).max(0.0);
            if max_scroll > 0.0 {
                let next = (st.scroll_y - (delta / 120.0) * 36.0).clamp(0.0, max_scroll);
                if (next - st.scroll_y).abs() >= 0.5 {
                    st.scroll_y = next;
                    st.invalidate();
                }
            }
            LRESULT(0)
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
            let next_hover = st
                .hit_test(x_dip, y_dip)
                .filter(|h| h.enabled)
                .map(|h| h.target);
            if next_hover != st.hovered {
                st.hovered = next_hover;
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
                let cur_id = if hand { IDC_HAND } else { IDC_ARROW };
                // SAFETY: Sets standard OS pointer cursor.
                unsafe {
                    if let Ok(cur) = LoadCursorW(None, cur_id) {
                        SetCursor(Some(cur));
                        return LRESULT(1);
                    }
                }
            }
            // SAFETY: Default cursor for non-client window borders.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_LBUTTONDOWN => {
            let (x_dip, y_dip) = lparam_to_dip(lparam, st.dpi_scale());
            if let Some(hit) = st.hit_test(x_dip, y_dip)
                && hit.enabled
            {
                st.pressed = Some(hit.target);
                // SAFETY: Captures pointer until `WM_LBUTTONUP`.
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
                    st.activate_target(hit);
                }
                st.invalidate();
            }
            LRESULT(0)
        }
        WM_KEYDOWN => {
            if (wparam.0 & 0xFFFF) as u16 == VK_ESCAPE.0 {
                let cancel = match st.mode {
                    DialogMode::Wizard => AppAction::WizardCancel,
                    DialogMode::AppSettings => AppAction::AppSettingsCancel,
                    DialogMode::Settings => AppAction::SettingsCancel,
                    DialogMode::NewDisk => AppAction::NewDiskCancel,
                };
                st.dispatch(cancel);
                return LRESULT(0);
            }
            // SAFETY: Default key handling.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
        WM_CLOSE => {
            let cancel = match st.mode {
                DialogMode::Wizard => AppAction::WizardCancel,
                DialogMode::AppSettings => AppAction::AppSettingsCancel,
                DialogMode::Settings => AppAction::SettingsCancel,
                DialogMode::NewDisk => AppAction::NewDiskCancel,
            };
            st.dispatch(cancel);
            st.closed = true;
            LRESULT(0)
        }
        WM_DESTROY => {
            // SAFETY: Reclaims the boxed `ModalState`.
            unsafe {
                SetWindowLongPtrW(hwnd, GWLP_USERDATA, 0);
                drop(Box::from_raw(state_ptr));
            }
            LRESULT(0)
        }
        _ => {
            // SAFETY: Default Win32 message handling.
            unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
        }
    }
}

fn app_category_icon(cat: AppSettingsCategory) -> &'static str {
    match cat {
        AppSettingsCategory::General => "\u{E713}", // Settings
        AppSettingsCategory::Display => "\u{E7F4}", // Monitor
        AppSettingsCategory::VirtualSwitches => "\u{E968}", // Ethernet / Switch
    }
}

fn category_icon(cat: SettingsCategory) -> &'static str {
    match cat {
        SettingsCategory::General => "\u{E946}",        // Info
        SettingsCategory::System => "\u{E950}",         // Component / CPU
        SettingsCategory::Firmware => "\u{E7F1}",       // ROM / Memory card
        SettingsCategory::Display => "\u{E7F4}",        // Monitor
        SettingsCategory::Storage => "\u{EDA2}",        // HardDrive
        SettingsCategory::Network => "\u{E839}",        // Ethernet / Network
        SettingsCategory::Devices => "\u{E756}",        // CommandPrompt
        SettingsCategory::ExpansionSlots => "\u{EA86}", // Puzzle / Expansion
        SettingsCategory::Debug => "\u{EBE8}",          // Bug
    }
}

fn lparam_to_dip(lparam: LPARAM, dpi_scale: f32) -> (f32, f32) {
    let x = (lparam.0 & 0xFFFF) as i16 as f32;
    let y = ((lparam.0 >> 16) & 0xFFFF) as i16 as f32;
    (x / dpi_scale, y / dpi_scale)
}
