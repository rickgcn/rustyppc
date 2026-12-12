//! Shared Direct2D Fluent declarative form renderer and native Win32 `EDIT` pool.
//!
//! Used by both the New Virtual Machine Wizard and the Machine Settings window to render
//! [`rustyppc_ui::core::forms::FormSection`] trees with consistent Windows 11 typography,
//! native text inputs, native popup menus for dropdowns/DIMM slots, and scroll clipping.

use std::collections::HashMap;

use rustyppc_ui::core::forms::{
    FieldActionId, FieldId, FieldKind, FormField, FormSection, SelectOption, StatusTone,
};
use windows::Win32::Foundation::{HWND, LPARAM, WPARAM};
use windows::Win32::Graphics::Gdi::HFONT;
use windows::Win32::UI::Input::KeyboardAndMouse::{EnableWindow, GetFocus};
use windows::Win32::UI::WindowsAndMessaging::{
    AppendMenuW, CreatePopupMenu, CreateWindowExW, DestroyMenu, ES_AUTOHSCROLL, ES_AUTOVSCROLL,
    ES_MULTILINE, ES_NUMBER, ES_WANTRETURN, GetWindowTextLengthW, GetWindowTextW, HMENU,
    MF_CHECKED, MF_STRING, MF_UNCHECKED, MoveWindow, SW_HIDE, SW_SHOW, SendMessageW,
    SetWindowTextW, ShowWindow, TPM_LEFTALIGN, TPM_RETURNCMD, TPM_TOPALIGN, TrackPopupMenu,
    WINDOW_STYLE, WM_SETFONT, WS_CHILD, WS_CLIPSIBLINGS, WS_TABSTOP, WS_VSCROLL,
};
use windows::core::{PCWSTR, w};

use crate::shell::win32::gfx::{D2dCanvas, RectF, TextAlign, TextStyle};
use crate::shell::win32::menu::{client_to_screen, to_wide};
use crate::shell::win32::theme::{Rgb, WinPalette};

const EM_SETCUEBANNER: u32 = 0x1501;
const EDIT_ID_BASE: u32 = 2100;

/// Interactive target inside a rendered form viewport.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FormHitTarget {
    Select {
        id: FieldId,
        options: Vec<SelectOption>,
        selected: usize,
    },
    DimmSlot {
        id: FieldId,
        slot: usize,
        current_mib: u32,
        allowed_mib: Vec<u32>,
    },
    Checkbox {
        id: FieldId,
        checked: bool,
    },
    Browse(FieldId),
    FieldAction(FieldActionId),
}

/// One clickable rectangle inside the form viewport.
#[derive(Debug, Clone)]
pub struct FormHit {
    pub rect: RectF,
    pub target: FormHitTarget,
    pub enabled: bool,
}

/// Desired placement and state of one native Win32 `EDIT` child control.
#[derive(Debug, Clone)]
pub struct EditPlacement {
    pub id: FieldId,
    pub rect: RectF,
    pub value: String,
    pub placeholder: &'static str,
    pub multiline: bool,
    pub numeric: bool,
    pub enabled: bool,
}

/// Result produced by one form render pass.
#[derive(Debug, Default)]
pub struct FormFrame {
    pub hits: Vec<FormHit>,
    pub edits: Vec<EditPlacement>,
    pub content_height: f32,
    pub viewport: RectF,
}

impl FormFrame {
    pub fn hit_test(&self, x: f32, y: f32) -> Option<&FormHit> {
        if !self.viewport.contains(x, y) {
            return None;
        }
        self.hits.iter().rev().find(|h| h.rect.contains(x, y))
    }
}

/// Maps a [`FieldId`] to a stable non-zero Win32 child control ID.
pub const fn field_to_ctrl_id(id: FieldId) -> u32 {
    EDIT_ID_BASE
        + match id {
            FieldId::VmName => 0,
            FieldId::VmNotes => 1,
            FieldId::MachineBoard => 2,
            FieldId::CpuModel => 3,
            FieldId::DimmSlots => 4,
            FieldId::RomPath => 5,
            FieldId::ScaleMode => 6,
            FieldId::FilterMode => 7,
            FieldId::SerialABackend => 8,
            FieldId::SerialATcpPort => 9,
            FieldId::SerialALogPath => 10,
            FieldId::FastIdle => 11,
            FieldId::GdbPort => 12,
            FieldId::NvramState => 13,
            FieldId::PramState => 14,
            FieldId::AppTheme => 15,
            FieldId::LibraryLocation => 16,
            FieldId::AppSwitchSelect => 17,
            FieldId::AppSwitchActions => 18,
            FieldId::AppSwitchName => 19,
            FieldId::AppSwitchMode => 20,
            FieldId::AppSwitchGateway => 21,
            FieldId::AppSwitchPrefixLen => 22,
            FieldId::AppSwitchDhcpEnabled => 23,
            FieldId::AppSwitchDhcpStart => 24,
            FieldId::AppSwitchDhcpEnd => 25,
            FieldId::AppSwitchStatus => 26,
            FieldId::EthSwitch => 27,
            FieldId::EthConnected => 28,
            FieldId::EthMac => 29,
            FieldId::EthActions => 30,
            FieldId::OnboardVideoVram => 96,
            FieldId::OnboardVideoMonitor => 97,
            FieldId::NewDiskPath => 98,
            FieldId::NewDiskSizeMib => 99,
            FieldId::CpuClockMhz => 100,
            FieldId::CpuEngine => 101,
            FieldId::RtcClock => 102,
            FieldId::AppSwitchTftpRoot => 103,
            FieldId::AppSwitchBootFile => 104,
            FieldId::AppSwitchNfsRoot => 105,
            FieldId::AppSwitchNfsExport => 106,
            FieldId::StorageDevice(slot) => 32 + (slot as u32) * 4,
            FieldId::StorageImage(slot) => 33 + (slot as u32) * 4,
            FieldId::StorageReadOnly(slot) => 34 + (slot as u32) * 4,
            FieldId::StorageActions(slot) => 35 + (slot as u32) * 4,
            FieldId::ExpansionDevice(slot) => 128 + (slot as u32),
            FieldId::ExpansionParam(slot, param) => 256 + (slot as u32) * 16 + (param as u32),
        }
}

/// Maps a Win32 child control ID back to [`FieldId`].
pub const fn ctrl_id_to_field(ctrl_id: u32) -> Option<FieldId> {
    match ctrl_id.checked_sub(EDIT_ID_BASE) {
        Some(0) => Some(FieldId::VmName),
        Some(1) => Some(FieldId::VmNotes),
        Some(2) => Some(FieldId::MachineBoard),
        Some(3) => Some(FieldId::CpuModel),
        Some(4) => Some(FieldId::DimmSlots),
        Some(5) => Some(FieldId::RomPath),
        Some(6) => Some(FieldId::ScaleMode),
        Some(7) => Some(FieldId::FilterMode),
        Some(8) => Some(FieldId::SerialABackend),
        Some(9) => Some(FieldId::SerialATcpPort),
        Some(10) => Some(FieldId::SerialALogPath),
        Some(11) => Some(FieldId::FastIdle),
        Some(12) => Some(FieldId::GdbPort),
        Some(13) => Some(FieldId::NvramState),
        Some(14) => Some(FieldId::PramState),
        Some(15) => Some(FieldId::AppTheme),
        Some(16) => Some(FieldId::LibraryLocation),
        Some(17) => Some(FieldId::AppSwitchSelect),
        Some(18) => Some(FieldId::AppSwitchActions),
        Some(19) => Some(FieldId::AppSwitchName),
        Some(20) => Some(FieldId::AppSwitchMode),
        Some(21) => Some(FieldId::AppSwitchGateway),
        Some(22) => Some(FieldId::AppSwitchPrefixLen),
        Some(23) => Some(FieldId::AppSwitchDhcpEnabled),
        Some(24) => Some(FieldId::AppSwitchDhcpStart),
        Some(25) => Some(FieldId::AppSwitchDhcpEnd),
        Some(26) => Some(FieldId::AppSwitchStatus),
        Some(27) => Some(FieldId::EthSwitch),
        Some(28) => Some(FieldId::EthConnected),
        Some(29) => Some(FieldId::EthMac),
        Some(30) => Some(FieldId::EthActions),
        Some(96) => Some(FieldId::OnboardVideoVram),
        Some(97) => Some(FieldId::OnboardVideoMonitor),
        Some(98) => Some(FieldId::NewDiskPath),
        Some(99) => Some(FieldId::NewDiskSizeMib),
        Some(100) => Some(FieldId::CpuClockMhz),
        Some(101) => Some(FieldId::CpuEngine),
        Some(102) => Some(FieldId::RtcClock),
        Some(103) => Some(FieldId::AppSwitchTftpRoot),
        Some(104) => Some(FieldId::AppSwitchBootFile),
        Some(105) => Some(FieldId::AppSwitchNfsRoot),
        Some(106) => Some(FieldId::AppSwitchNfsExport),
        Some(n) if n >= 32 && n < 96 => {
            let slot = ((n - 32) / 4) as u8;
            match (n - 32) % 4 {
                0 => Some(FieldId::StorageDevice(slot)),
                1 => Some(FieldId::StorageImage(slot)),
                2 => Some(FieldId::StorageReadOnly(slot)),
                _ => Some(FieldId::StorageActions(slot)),
            }
        }
        Some(n) if n >= 128 && n < 192 => Some(FieldId::ExpansionDevice((n - 128) as u8)),
        Some(n) if n >= 256 && n < 512 => {
            let off = n - 256;
            Some(FieldId::ExpansionParam((off / 16) as u8, (off % 16) as u8))
        }
        _ => None,
    }
}

struct ManagedEdit {
    hwnd: HWND,
    last_synced: String,
    visible: bool,
}

/// Pool of native Win32 `EDIT` controls synchronized with declarative form layouts.
#[derive(Default)]
pub struct EditPool {
    controls: HashMap<FieldId, ManagedEdit>,
    focused: Option<FieldId>,
    suppress_change: bool,
}

impl EditPool {
    pub fn is_focused(&self, id: FieldId) -> bool {
        self.focused == Some(id)
    }

    pub fn set_focused(&mut self, id: Option<FieldId>) {
        self.focused = id;
    }

    pub fn is_suppressed(&self) -> bool {
        self.suppress_change
    }

    pub fn read_text(&self, id: FieldId) -> String {
        let Some(entry) = self.controls.get(&id) else {
            return String::new();
        };
        read_edit_text(entry.hwnd)
    }

    /// Marks `id`'s cached text as matching `text` (called after user edits via `EN_CHANGE`).
    pub fn record_user_text(&mut self, id: FieldId, text: String) {
        if let Some(entry) = self.controls.get_mut(&id) {
            entry.last_synced = text;
        }
    }

    /// Updates DPI-scaled GDI font on all created `EDIT` child windows.
    pub fn apply_font(&self, font: HFONT) {
        if font.0.is_null() {
            return;
        }
        for entry in self.controls.values() {
            // SAFETY: Valid child `EDIT` handle and live `HFONT`.
            unsafe {
                let _ = SendMessageW(
                    entry.hwnd,
                    WM_SETFONT,
                    Some(WPARAM(font.0 as usize)),
                    Some(LPARAM(1)),
                );
            }
        }
    }

    /// Invalidates all visible child `EDIT` controls (e.g. after theme change).
    pub fn invalidate_all(&self) {
        for entry in self.controls.values() {
            if entry.visible {
                // SAFETY: Valid child `EDIT` handle.
                unsafe {
                    let _ =
                        windows::Win32::Graphics::Gdi::InvalidateRect(Some(entry.hwnd), None, true);
                }
            }
        }
    }

    /// Synchronizes child `EDIT` positions, visibility, enablement, and text against `frame`.
    pub fn sync(&mut self, parent: HWND, frame: &FormFrame, dpi_scale: f32, font: HFONT) {
        // Hide controls no longer present in the current step/category or scrolled out of view.
        for (&id, entry) in &mut self.controls {
            let keep = frame.edits.iter().any(|p| {
                p.id == id
                    && p.rect.y >= frame.viewport.y + 2.0
                    && p.rect.bottom() <= frame.viewport.bottom() - 2.0
            });
            if !keep && entry.visible {
                entry.visible = false;
                // SAFETY: Hides offscreen or inactive child `EDIT`.
                unsafe {
                    let _ = ShowWindow(entry.hwnd, SW_HIDE);
                }
            }
        }

        // SAFETY: Query focus once to avoid clobbering user caret while typing.
        let focused_hwnd = unsafe { GetFocus() };

        for p in &frame.edits {
            let fully_visible = p.rect.y >= frame.viewport.y + 2.0
                && p.rect.bottom() <= frame.viewport.bottom() - 2.0;

            let entry = self.controls.entry(p.id).or_insert_with(|| {
                let hwnd =
                    create_form_edit(parent, p.id, p.placeholder, p.multiline, p.numeric, font);
                ManagedEdit {
                    hwnd,
                    last_synced: String::new(),
                    visible: false,
                }
            });

            if entry.hwnd.0.is_null() {
                continue;
            }

            if !fully_visible {
                if entry.visible {
                    entry.visible = false;
                    // SAFETY: Hides clipped `EDIT`.
                    unsafe {
                        let _ = ShowWindow(entry.hwnd, SW_HIDE);
                    }
                }
                continue;
            }

            // Update text when changed externally (e.g. Browse button or category switch).
            let has_focus = entry.hwnd == focused_hwnd;
            if entry.last_synced != p.value && !has_focus {
                self.suppress_change = true;
                let wide = to_wide(&p.value);
                // SAFETY: Sets UTF-16 text on valid child `EDIT`.
                unsafe {
                    let _ = SetWindowTextW(entry.hwnd, PCWSTR(wide.as_ptr()));
                }
                entry.last_synced = p.value.clone();
                self.suppress_change = false;
            }

            // SAFETY: Enables/disables and positions child `EDIT` inside its Fluent input frame.
            unsafe {
                let _ = EnableWindow(entry.hwnd, p.enabled);
                let _ = MoveWindow(
                    entry.hwnd,
                    (p.rect.x * dpi_scale).round() as i32,
                    (p.rect.y * dpi_scale).round() as i32,
                    (p.rect.w * dpi_scale).round() as i32,
                    (p.rect.h * dpi_scale).round() as i32,
                    true,
                );
                if !entry.visible {
                    let _ = ShowWindow(entry.hwnd, SW_SHOW);
                    entry.visible = true;
                }
            }
        }
    }
}

/// Renders all [`FormSection`] cards inside `viewport` scrolled vertically by `scroll_y`.
#[allow(clippy::too_many_arguments)]
pub fn render_form_sections(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    sections: &[FormSection],
    viewport: RectF,
    scroll_y: f32,
    hovered: Option<&FormHitTarget>,
    pressed: Option<&FormHitTarget>,
    edits: &EditPool,
) -> FormFrame {
    let mut frame = FormFrame {
        viewport,
        ..Default::default()
    };

    canvas.push_clip(viewport);

    let pad_x = 20.0;
    let pad_top = 16.0;
    let card_w = (viewport.w - pad_x * 2.0 - 8.0).max(200.0);
    let card_x = viewport.x + pad_x;
    let mut y = viewport.y + pad_top - scroll_y;

    for section in sections {
        let card_h = measure_section_height(section, card_w);
        let card_rect = RectF::new(card_x, y, card_w, card_h);

        if card_rect.bottom() >= viewport.y && card_rect.y <= viewport.bottom() {
            canvas.fill_rounded_rect(card_rect, 8.0, palette.bg_card.d2d());
            canvas.stroke_rounded_rect(card_rect, 8.0, 1.0, palette.border.d2d());

            let inner_x = card_rect.x + 16.0;
            let inner_w = (card_rect.w - 32.0).max(120.0);

            canvas.draw_text(
                section.title,
                RectF::new(inner_x, card_rect.y + 12.0, inner_w, 20.0),
                TextStyle::SectionTitle,
                TextAlign::Left,
                true,
                palette.text_primary.d2d(),
            );
            canvas.draw_line(
                inner_x,
                card_rect.y + 39.5,
                card_rect.right() - 16.0,
                card_rect.y + 39.5,
                1.0,
                palette.border.d2d(),
            );

            let mut fy = card_rect.y + 50.0;
            for field in &section.fields {
                let fh = render_field(
                    canvas, palette, field, inner_x, fy, inner_w, hovered, pressed, edits,
                    &mut frame,
                );
                fy += fh + 14.0;
            }
        }

        y += card_h + 14.0;
    }

    let content_height = (y + scroll_y) - viewport.y + 4.0;
    frame.content_height = content_height;

    // Subtle Fluent scrollbar indicator when overflowing.
    if content_height > viewport.h + 2.0 {
        let track_h = (viewport.h - 16.0).max(24.0);
        let thumb_h = ((viewport.h / content_height) * track_h).clamp(28.0, track_h);
        let max_scroll = (content_height - viewport.h).max(1.0);
        let ratio = (scroll_y / max_scroll).clamp(0.0, 1.0);
        let thumb_y = viewport.y + 8.0 + ratio * (track_h - thumb_h);
        let thumb = RectF::new(viewport.right() - 8.0, thumb_y, 4.0, thumb_h);
        canvas.fill_rounded_rect(thumb, 2.0, palette.border_strong.d2d_alpha(0.75));
    }

    canvas.pop_clip();
    frame
}

fn measure_section_height(section: &FormSection, card_w: f32) -> f32 {
    let inner_w = (card_w - 32.0).max(120.0);
    let mut h = 50.0;
    for (idx, field) in section.fields.iter().enumerate() {
        h += measure_field_height(field, inner_w);
        if idx + 1 < section.fields.len() {
            h += 14.0;
        }
    }
    h + 16.0
}

fn measure_field_height(field: &FormField, _w: f32) -> f32 {
    let has_help = !field.enabled.reason().unwrap_or(field.help).is_empty();
    let help_h = if has_help { 18.0 } else { 0.0 };
    match &field.kind {
        FieldKind::Text {
            multiline: true, ..
        } => 20.0 + 74.0 + help_h,
        FieldKind::Text {
            multiline: false, ..
        } => 20.0 + 30.0 + help_h,
        FieldKind::PathPicker { status, .. } => {
            20.0 + 30.0 + if status.is_some() { 22.0 } else { 0.0 } + help_h
        }
        FieldKind::Select { .. } => 20.0 + 30.0 + help_h,
        FieldKind::IntNumber { .. } => 20.0 + 30.0 + help_h,
        FieldKind::Checkbox { .. } => 24.0 + help_h,
        FieldKind::DimmEditor { dimms, error, .. } => {
            let rows = dimms.len().max(1).div_ceil(4) as f32;
            24.0 + rows * 54.0
                + (rows - 1.0).max(0.0) * 8.0
                + if error.is_some() { 22.0 } else { 0.0 }
                + help_h
        }
        FieldKind::ActionRow { .. } => 20.0 + 28.0 + help_h,
        FieldKind::ReadOnly { .. } => 20.0 + 28.0 + help_h,
    }
}

#[allow(clippy::too_many_arguments)]
fn render_field(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    field: &FormField,
    x: f32,
    y: f32,
    w: f32,
    hovered: Option<&FormHitTarget>,
    pressed: Option<&FormHitTarget>,
    edits: &EditPool,
    frame: &mut FormFrame,
) -> f32 {
    let enabled = field.enabled.is_enabled();
    let label_color = if enabled {
        palette.text_primary
    } else {
        palette.text_muted
    };
    let help_text = field.enabled.reason().unwrap_or(field.help);

    match &field.kind {
        FieldKind::Text {
            value,
            placeholder,
            multiline,
        } => {
            canvas.draw_text(
                field.label,
                RectF::new(x, y, w, 18.0),
                TextStyle::BodyMedium,
                TextAlign::Left,
                true,
                label_color.d2d(),
            );
            let box_h = if *multiline { 74.0 } else { 30.0 };
            let box_rect = RectF::new(x, y + 20.0, w, box_h);
            draw_input_frame(
                canvas,
                palette,
                box_rect,
                enabled,
                edits.is_focused(field.id),
            );
            frame.edits.push(EditPlacement {
                id: field.id,
                rect: RectF::new(
                    box_rect.x + 8.0,
                    box_rect.y + 5.0,
                    (box_rect.w - 16.0).max(20.0),
                    (box_rect.h - 10.0).max(16.0),
                ),
                value: value.clone(),
                placeholder,
                multiline: *multiline,
                numeric: false,
                enabled,
            });
            let mut cur_y = box_rect.bottom();
            if !help_text.is_empty() {
                canvas.draw_text(
                    help_text,
                    RectF::new(x, cur_y + 3.0, w, 15.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.text_muted.d2d(),
                );
                cur_y += 18.0;
            }
            cur_y - y
        }
        FieldKind::PathPicker {
            value,
            placeholder,
            browse_label,
            secondary_action,
            status,
        } => {
            canvas.draw_text(
                field.label,
                RectF::new(x, y, w, 18.0),
                TextStyle::BodyMedium,
                TextAlign::Left,
                true,
                label_color.d2d(),
            );
            let browse_w = 84.0;
            let sec_w = if secondary_action.is_some() {
                72.0
            } else {
                0.0
            };
            let extra_w = if secondary_action.is_some() {
                browse_w + sec_w + 16.0
            } else {
                browse_w + 8.0
            };
            let box_rect = RectF::new(x, y + 20.0, (w - extra_w).max(100.0), 30.0);
            let btn_rect = RectF::new(box_rect.right() + 8.0, y + 20.0, browse_w, 30.0);

            draw_input_frame(
                canvas,
                palette,
                box_rect,
                enabled,
                edits.is_focused(field.id),
            );
            frame.edits.push(EditPlacement {
                id: field.id,
                rect: RectF::new(
                    box_rect.x + 8.0,
                    box_rect.y + 5.0,
                    (box_rect.w - 16.0).max(20.0),
                    (box_rect.h - 10.0).max(16.0),
                ),
                value: value.clone(),
                placeholder,
                multiline: false,
                numeric: false,
                enabled,
            });

            let browse_target = FormHitTarget::Browse(field.id);
            draw_form_button(
                canvas,
                palette,
                btn_rect,
                browse_label,
                enabled,
                hovered == Some(&browse_target),
                pressed == Some(&browse_target),
            );
            frame.hits.push(FormHit {
                rect: btn_rect,
                target: browse_target,
                enabled,
            });

            if let Some(act) = secondary_action {
                let sec_rect = RectF::new(btn_rect.right() + 8.0, y + 20.0, sec_w, 30.0);
                let sec_enabled = act.enabled.is_enabled();
                let sec_target = FormHitTarget::FieldAction(act.id);
                draw_form_button(
                    canvas,
                    palette,
                    sec_rect,
                    act.label,
                    sec_enabled,
                    hovered == Some(&sec_target),
                    pressed == Some(&sec_target),
                );
                frame.hits.push(FormHit {
                    rect: sec_rect,
                    target: sec_target,
                    enabled: sec_enabled,
                });
            }

            let mut cur_y = box_rect.bottom();
            if let Some(st) = status {
                let c = tone_color(palette, st.tone);
                canvas.fill_circle(x + 4.0, cur_y + 12.0, 3.2, c.d2d());
                canvas.draw_text(
                    &st.text,
                    RectF::new(x + 14.0, cur_y + 4.0, w - 14.0, 16.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    c.d2d(),
                );
                cur_y += 22.0;
            }
            if !help_text.is_empty() {
                canvas.draw_text(
                    help_text,
                    RectF::new(x, cur_y + 3.0, w, 15.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.text_muted.d2d(),
                );
                cur_y += 18.0;
            }
            cur_y - y
        }
        FieldKind::Select { options, selected } => {
            canvas.draw_text(
                field.label,
                RectF::new(x, y, w, 18.0),
                TextStyle::BodyMedium,
                TextAlign::Left,
                true,
                label_color.d2d(),
            );
            let box_rect = RectF::new(x, y + 20.0, w, 30.0);
            let target = FormHitTarget::Select {
                id: field.id,
                options: options.clone(),
                selected: *selected,
            };
            let hot = enabled && hovered == Some(&target);
            let down = enabled && pressed == Some(&target);
            let bg = if !enabled {
                palette.bg_control
            } else if down {
                palette.bg_pressed
            } else if hot {
                palette.bg_hover
            } else {
                palette.bg_input
            };
            canvas.fill_rounded_rect(box_rect, 4.0, bg.d2d());
            canvas.stroke_rounded_rect(
                box_rect,
                4.0,
                1.0,
                if hot {
                    palette.border_strong.d2d()
                } else {
                    palette.border.d2d()
                },
            );

            let display = options
                .get(*selected)
                .map(|o| match &o.subtitle {
                    Some(sub) => format!("{}  —  {sub}", o.label),
                    None => o.label.clone(),
                })
                .unwrap_or_else(|| "(none)".to_owned());
            canvas.draw_text(
                &display,
                RectF::new(
                    box_rect.x + 10.0,
                    box_rect.y,
                    (box_rect.w - 34.0).max(20.0),
                    box_rect.h,
                ),
                TextStyle::Body,
                TextAlign::Left,
                true,
                if enabled {
                    palette.text_primary.d2d()
                } else {
                    palette.text_muted.d2d()
                },
            );
            canvas.draw_text(
                "\u{E70D}",
                RectF::new(box_rect.right() - 26.0, box_rect.y, 22.0, box_rect.h),
                TextStyle::IconSmall,
                TextAlign::Center,
                true,
                palette.text_secondary.d2d(),
            );
            frame.hits.push(FormHit {
                rect: box_rect,
                target,
                enabled,
            });
            let mut cur_y = box_rect.bottom();
            if !help_text.is_empty() {
                canvas.draw_text(
                    help_text,
                    RectF::new(x, cur_y + 3.0, w, 15.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.text_muted.d2d(),
                );
                cur_y += 18.0;
            }
            cur_y - y
        }
        FieldKind::IntNumber { value, min, max } => {
            canvas.draw_text(
                field.label,
                RectF::new(x, y, w, 18.0),
                TextStyle::BodyMedium,
                TextAlign::Left,
                true,
                label_color.d2d(),
            );
            let box_w = 132.0;
            let box_rect = RectF::new(x, y + 20.0, box_w, 30.0);
            draw_input_frame(
                canvas,
                palette,
                box_rect,
                enabled,
                edits.is_focused(field.id),
            );
            frame.edits.push(EditPlacement {
                id: field.id,
                rect: RectF::new(
                    box_rect.x + 8.0,
                    box_rect.y + 5.0,
                    (box_rect.w - 16.0).max(20.0),
                    (box_rect.h - 10.0).max(16.0),
                ),
                value: value.to_string(),
                placeholder: "",
                multiline: false,
                numeric: true,
                enabled,
            });
            canvas.draw_text(
                &format!("Range: {min} – {max}"),
                RectF::new(
                    box_rect.right() + 12.0,
                    box_rect.y,
                    (w - box_w - 12.0).max(40.0),
                    30.0,
                ),
                TextStyle::Caption,
                TextAlign::Left,
                true,
                palette.text_muted.d2d(),
            );
            let mut cur_y = box_rect.bottom();
            if !help_text.is_empty() {
                canvas.draw_text(
                    help_text,
                    RectF::new(x, cur_y + 3.0, w, 15.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.text_muted.d2d(),
                );
                cur_y += 18.0;
            }
            cur_y - y
        }
        FieldKind::Checkbox { checked } => {
            let row_rect = RectF::new(x, y, w, 24.0);
            let target = FormHitTarget::Checkbox {
                id: field.id,
                checked: *checked,
            };
            let hot = enabled && hovered == Some(&target);
            let box_rect = RectF::new(x, y + 3.0, 18.0, 18.0);
            if *checked {
                let fill = if !enabled {
                    palette.border_strong
                } else if hot {
                    palette.accent_hover
                } else {
                    palette.accent
                };
                canvas.fill_rounded_rect(box_rect, 3.5, fill.d2d());
                canvas.draw_text(
                    "\u{E73E}",
                    box_rect,
                    TextStyle::IconSmall,
                    TextAlign::Center,
                    true,
                    palette.accent_text.d2d(),
                );
            } else {
                canvas.fill_rounded_rect(
                    box_rect,
                    3.5,
                    if hot {
                        palette.bg_hover.d2d()
                    } else {
                        palette.bg_input.d2d()
                    },
                );
                canvas.stroke_rounded_rect(
                    box_rect,
                    3.5,
                    1.2,
                    if hot {
                        palette.accent.d2d()
                    } else {
                        palette.border_strong.d2d()
                    },
                );
            }
            canvas.draw_text(
                field.label,
                RectF::new(x + 26.0, y, (w - 26.0).max(40.0), 24.0),
                TextStyle::Body,
                TextAlign::Left,
                true,
                label_color.d2d(),
            );
            frame.hits.push(FormHit {
                rect: row_rect,
                target,
                enabled,
            });
            let mut cur_y = y + 24.0;
            if !help_text.is_empty() {
                canvas.draw_text(
                    help_text,
                    RectF::new(x + 26.0, cur_y + 2.0, (w - 26.0).max(40.0), 16.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.text_muted.d2d(),
                );
                cur_y += 18.0;
            }
            cur_y - y
        }
        FieldKind::DimmEditor {
            dimms,
            allowed_dimm_mib,
            min_total_mib,
            max_total_mib,
            error,
        } => {
            let total_mib: u32 = dimms.iter().copied().sum();
            canvas.draw_text(
                field.label,
                RectF::new(x, y, w * 0.55, 20.0),
                TextStyle::BodyMedium,
                TextAlign::Left,
                true,
                label_color.d2d(),
            );

            // Right-aligned live total RAM pill.
            let total_label =
                format!("Total: {total_mib} MiB ({min_total_mib}–{max_total_mib} MiB)");
            let total_color = if error.is_some() {
                palette.faulted
            } else {
                palette.text_secondary
            };
            canvas.draw_text(
                &total_label,
                RectF::new(x + w * 0.45, y, w * 0.55, 20.0),
                TextStyle::MonoSmall,
                TextAlign::Right,
                true,
                total_color.d2d(),
            );

            // Grid of per-slot clickable dropdown cards (up to 4 per row).
            let count = dimms.len().max(1);
            let cols = count.min(4);
            let gap = 10.0;
            let slot_w = ((w - gap * ((cols - 1) as f32)) / (cols as f32)).max(90.0);
            let slot_h = 54.0;
            let grid_y = y + 24.0;

            for (idx, &mib) in dimms.iter().enumerate() {
                let col = idx % 4;
                let row = idx / 4;
                let sx = x + (col as f32) * (slot_w + gap);
                let sy = grid_y + (row as f32) * (slot_h + 8.0);
                let s_rect = RectF::new(sx, sy, slot_w, slot_h);

                let target = FormHitTarget::DimmSlot {
                    id: field.id,
                    slot: idx,
                    current_mib: mib,
                    allowed_mib: allowed_dimm_mib.clone(),
                };
                let hot = enabled && hovered == Some(&target);
                let down = enabled && pressed == Some(&target);

                let (fill, border) = if !enabled {
                    (palette.bg_control.d2d(), palette.border.d2d())
                } else if mib > 0 {
                    let alpha = if down {
                        0.26
                    } else if hot {
                        0.20
                    } else {
                        0.13
                    };
                    (
                        palette.accent.d2d_alpha(alpha),
                        palette.accent.d2d_alpha(0.65),
                    )
                } else if down {
                    (palette.bg_pressed.d2d(), palette.border_strong.d2d())
                } else if hot {
                    (palette.bg_hover.d2d(), palette.border_strong.d2d())
                } else {
                    (palette.bg_input.d2d(), palette.border.d2d())
                };

                canvas.fill_rounded_rect(s_rect, 6.0, fill);
                canvas.stroke_rounded_rect(s_rect, 6.0, 1.0, border);

                canvas.draw_text(
                    &format!("Slot {idx}"),
                    RectF::new(s_rect.x + 10.0, s_rect.y + 7.0, s_rect.w - 20.0, 15.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.text_muted.d2d(),
                );
                let val_str = if mib == 0 {
                    "Empty".to_owned()
                } else {
                    format!("{mib} MiB")
                };
                canvas.draw_text(
                    &val_str,
                    RectF::new(
                        s_rect.x + 10.0,
                        s_rect.y + 25.0,
                        (s_rect.w - 30.0).max(24.0),
                        22.0,
                    ),
                    TextStyle::BodyMedium,
                    TextAlign::Left,
                    true,
                    if !enabled || mib == 0 {
                        palette.text_secondary.d2d()
                    } else {
                        palette.text_primary.d2d()
                    },
                );
                canvas.draw_text(
                    "\u{E70D}",
                    RectF::new(s_rect.right() - 24.0, s_rect.y + 25.0, 18.0, 22.0),
                    TextStyle::IconSmall,
                    TextAlign::Center,
                    true,
                    palette.text_muted.d2d(),
                );

                frame.hits.push(FormHit {
                    rect: s_rect,
                    target,
                    enabled,
                });
            }

            let rows = count.div_ceil(4) as f32;
            let mut cur_y = grid_y + rows * slot_h + (rows - 1.0).max(0.0) * 8.0;
            if let Some(err) = error {
                canvas.fill_circle(x + 4.0, cur_y + 12.0, 3.2, palette.faulted.d2d());
                canvas.draw_text(
                    err,
                    RectF::new(x + 14.0, cur_y + 4.0, w - 14.0, 16.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.faulted.d2d(),
                );
                cur_y += 22.0;
            }
            if !help_text.is_empty() {
                canvas.draw_text(
                    help_text,
                    RectF::new(x, cur_y + 3.0, w, 15.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.text_muted.d2d(),
                );
                cur_y += 18.0;
            }
            cur_y - y
        }
        FieldKind::ActionRow { status, actions } => {
            canvas.draw_text(
                field.label,
                RectF::new(x, y, w, 18.0),
                TextStyle::BodyMedium,
                TextAlign::Left,
                true,
                label_color.d2d(),
            );
            let row_y = y + 20.0;
            let mut right_edge = x + w;
            for act in actions.iter().rev() {
                let bw =
                    (canvas.measure_text_width(act.label, TextStyle::BodyMedium) + 22.0).max(66.0);
                let b_rect = RectF::new(right_edge - bw, row_y, bw, 28.0);
                let act_enabled = enabled && act.enabled.is_enabled();
                let target = FormHitTarget::FieldAction(act.id);
                draw_form_button(
                    canvas,
                    palette,
                    b_rect,
                    act.label,
                    act_enabled,
                    hovered == Some(&target),
                    pressed == Some(&target),
                );
                frame.hits.push(FormHit {
                    rect: b_rect,
                    target,
                    enabled: act_enabled,
                });
                right_edge -= bw + 6.0;
            }
            canvas.draw_text(
                status,
                RectF::new(x, row_y, (right_edge - x - 8.0).max(40.0), 28.0),
                TextStyle::Body,
                TextAlign::Left,
                true,
                palette.text_secondary.d2d(),
            );
            let mut cur_y = row_y + 28.0;
            if !help_text.is_empty() {
                canvas.draw_text(
                    help_text,
                    RectF::new(x, cur_y + 3.0, w, 15.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.text_muted.d2d(),
                );
                cur_y += 18.0;
            }
            cur_y - y
        }
        FieldKind::ReadOnly { value } => {
            canvas.draw_text(
                field.label,
                RectF::new(x, y, w, 18.0),
                TextStyle::BodyMedium,
                TextAlign::Left,
                true,
                palette.text_secondary.d2d(),
            );
            let ro = RectF::new(x, y + 20.0, w, 28.0);
            canvas.fill_rounded_rect(ro, 4.0, palette.bg_control.d2d());
            canvas.stroke_rounded_rect(ro, 4.0, 1.0, palette.border.d2d());
            canvas.draw_text(
                value,
                RectF::new(ro.x + 10.0, ro.y, (ro.w - 20.0).max(20.0), ro.h),
                TextStyle::Body,
                TextAlign::Left,
                true,
                palette.text_primary.d2d(),
            );
            let mut cur_y = ro.bottom();
            if !help_text.is_empty() {
                canvas.draw_text(
                    help_text,
                    RectF::new(x, cur_y + 3.0, w, 15.0),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.text_muted.d2d(),
                );
                cur_y += 18.0;
            }
            cur_y - y
        }
    }
}

/// Opens a native Win32 popup menu beneath `anchor_dip` and returns the chosen 0-based index.
pub fn show_popup_choices(
    hwnd: HWND,
    anchor_dip: RectF,
    dpi_scale: f32,
    items: &[String],
    checked_index: Option<usize>,
) -> Option<usize> {
    let (sx, sy) = client_to_screen(
        hwnd,
        (anchor_dip.x * dpi_scale).round() as i32,
        (anchor_dip.bottom() * dpi_scale).round() as i32,
    );
    // SAFETY: Creates and immediately destroys a transient Win32 popup menu.
    unsafe {
        let popup = CreatePopupMenu().ok()?;
        for (i, label) in items.iter().enumerate() {
            let wide = to_wide(label);
            let flags = MF_STRING
                | if checked_index == Some(i) {
                    MF_CHECKED
                } else {
                    MF_UNCHECKED
                };
            let _ = AppendMenuW(popup, flags, i + 1, PCWSTR(wide.as_ptr()));
        }
        let picked = TrackPopupMenu(
            popup,
            TPM_LEFTALIGN | TPM_TOPALIGN | TPM_RETURNCMD,
            sx,
            sy,
            None,
            hwnd,
            None,
        );
        let _ = DestroyMenu(popup);
        if picked.as_bool() {
            (picked.0 as usize).checked_sub(1)
        } else {
            None
        }
    }
}

fn draw_input_frame(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    rect: RectF,
    enabled: bool,
    focused: bool,
) {
    let bg = if enabled {
        palette.bg_input
    } else {
        palette.bg_control
    };
    canvas.fill_rounded_rect(rect, 4.0, bg.d2d());
    canvas.stroke_rounded_rect(
        rect,
        4.0,
        1.0,
        if focused && enabled {
            palette.accent.d2d()
        } else {
            palette.border.d2d()
        },
    );
    if focused && enabled {
        canvas.draw_line(
            rect.x + 3.0,
            rect.bottom() - 1.0,
            rect.right() - 3.0,
            rect.bottom() - 1.0,
            2.0,
            palette.accent.d2d(),
        );
    }
}

fn draw_form_button(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    rect: RectF,
    label: &str,
    enabled: bool,
    hot: bool,
    down: bool,
) {
    let (bg, border, fg) = if !enabled {
        (palette.bg_control, palette.border, palette.text_muted)
    } else if down {
        (
            palette.bg_pressed,
            palette.border_strong,
            palette.text_primary,
        )
    } else if hot {
        (
            palette.bg_hover,
            palette.border_strong,
            palette.text_primary,
        )
    } else {
        (
            palette.bg_control,
            palette.border_strong,
            palette.text_primary,
        )
    };
    canvas.fill_rounded_rect(rect, 4.0, bg.d2d());
    canvas.stroke_rounded_rect(rect, 4.0, 1.0, border.d2d());
    canvas.draw_text(
        label,
        rect,
        TextStyle::BodyMedium,
        TextAlign::Center,
        true,
        fg.d2d(),
    );
}

fn tone_color(palette: &WinPalette, tone: StatusTone) -> Rgb {
    match tone {
        StatusTone::Ok => palette.running,
        StatusTone::Warn => palette.paused,
        StatusTone::Error => palette.faulted,
        StatusTone::Neutral => palette.text_secondary,
    }
}

fn create_form_edit(
    parent: HWND,
    id: FieldId,
    placeholder: &str,
    multiline: bool,
    numeric: bool,
    font: HFONT,
) -> HWND {
    let mut style = WS_CHILD | WS_CLIPSIBLINGS | WS_TABSTOP;
    if multiline {
        style |= WINDOW_STYLE((ES_MULTILINE | ES_AUTOVSCROLL | ES_WANTRETURN) as u32) | WS_VSCROLL;
    } else {
        style |= WINDOW_STYLE(ES_AUTOHSCROLL as u32);
        if numeric {
            style |= WINDOW_STYLE(ES_NUMBER as u32);
        }
    }
    // SAFETY: Standard Win32 `EDIT` child creation bound to `parent`.
    unsafe {
        let Ok(edit) = CreateWindowExW(
            Default::default(),
            w!("EDIT"),
            w!(""),
            style,
            0,
            0,
            100,
            20,
            Some(parent),
            Some(HMENU(field_to_ctrl_id(id) as usize as *mut std::ffi::c_void)),
            None,
            None,
        ) else {
            return HWND::default();
        };
        if !font.0.is_null() {
            let _ = SendMessageW(
                edit,
                WM_SETFONT,
                Some(WPARAM(font.0 as usize)),
                Some(LPARAM(0)),
            );
        }
        if !multiline && !placeholder.is_empty() {
            let cue = to_wide(placeholder);
            let _ = SendMessageW(
                edit,
                EM_SETCUEBANNER,
                Some(WPARAM(1)),
                Some(LPARAM(cue.as_ptr() as isize)),
            );
        }
        edit
    }
}

fn read_edit_text(hwnd: HWND) -> String {
    if hwnd.0.is_null() {
        return String::new();
    }
    // SAFETY: Reads UTF-16 text from valid child `EDIT`.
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
