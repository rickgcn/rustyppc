//! Direct2D layout, hit-testing, and painting for the main Win32 VM Manager window.
//!
//! Renders the Windows 11 Fluent Command Bar, draggable left VM Library sidebar, VMware-style
//! right workspace pane (Welcome / Stopped Machine Summary / Active Display), and bottom
//! 86Box-style status bar with clickable hardware activity LEDs.

use rustyppc_ui::core::controller::{
    AppController, CommandId, LiveDisplayModel, MachineSummary, RightPaneView, SidebarRow,
    StatusBarModel, ToolbarItem,
};
use rustyppc_ui::core::forms::StatusTone;
use rustyppc_vmm::state::VmState;

use crate::shell::win32::gfx::{D2dCanvas, RectF, TextAlign, TextStyle};
use crate::shell::win32::theme::{Rgb, WinPalette};

/// Height of the top context-sensitive Command Bar in logical DIPs.
pub const TOOLBAR_H: f32 = 40.0;
/// Height of the bottom 86Box-style status bar in logical DIPs.
pub const STATUSBAR_H: f32 = 28.0;
/// Default width of the left VM Library sidebar in logical DIPs.
pub const SIDEBAR_DEFAULT_W: f32 = 252.0;
/// Minimum user-resizable sidebar width in logical DIPs.
pub const SIDEBAR_MIN_W: f32 = 200.0;
/// Maximum user-resizable sidebar width in logical DIPs.
pub const SIDEBAR_MAX_W: f32 = 360.0;
/// Width of the draggable splitter hit zone in logical DIPs.
const SPLITTER_HIT_W: f32 = 6.0;

/// Interactive target produced by layout for pointer hover, press, click, and context menus.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HitTarget {
    Command(CommandId),
    CommandDropdown {
        anchor_cmd: CommandId,
        commands: Vec<CommandId>,
    },
    SelectVm(String),
    Splitter,
    DisplayArea,
    StatusIndicator(&'static str),
}

/// One clickable or hoverable rectangle in logical DIPs.
#[derive(Debug, Clone)]
pub struct HitRegion {
    pub rect: RectF,
    pub target: HitTarget,
    pub enabled: bool,
    pub hand_cursor: bool,
    pub resize_cursor: bool,
    pub tooltip: Option<String>,
}

/// Ephemeral pointer interaction state owned by the main window.
#[derive(Debug, Default, Clone)]
pub struct PointerState {
    pub mouse_x: f32,
    pub mouse_y: f32,
    pub hovered: Option<HitTarget>,
    pub pressed: Option<HitTarget>,
    pub dragging_splitter: bool,
    pub search_focused: bool,
}

/// Layout geometry computed during each frame for positioning native child controls and hit testing.
#[derive(Debug, Default)]
pub struct FrameLayout {
    pub hits: Vec<HitRegion>,
    pub search_edit_rect: RectF,
    pub display_rect: Option<RectF>,
}

impl FrameLayout {
    /// Finds the topmost interactive hit region at `(x, y)` in logical DIPs.
    pub fn hit_test(&self, x: f32, y: f32) -> Option<&HitRegion> {
        self.hits.iter().rev().find(|h| h.rect.contains(x, y))
    }
}

/// Renders the entire main window client area and returns updated hit regions and child rects.
#[allow(clippy::too_many_arguments)]
pub fn render_main_window(
    canvas: &mut D2dCanvas,
    ctrl: &AppController,
    palette: &WinPalette,
    pointer: &PointerState,
    client_w: f32,
    client_h: f32,
    sidebar_w: f32,
    fullscreen: bool,
) -> FrameLayout {
    let mut layout = FrameLayout::default();

    if fullscreen {
        let full = RectF::new(0.0, 0.0, client_w, client_h);
        if let RightPaneView::Display(ref disp) = ctrl.right_pane() {
            render_display_placeholder(canvas, palette, full, disp, &mut layout);
        } else {
            canvas.fill_rect(full, palette.bg_canvas.d2d());
        }
        return layout;
    }

    let eff_sidebar_w = sidebar_w.clamp(SIDEBAR_MIN_W, (client_w - 320.0).max(SIDEBAR_MIN_W));
    let body_y = TOOLBAR_H;
    let body_h = (client_h - TOOLBAR_H - STATUSBAR_H).max(0.0);

    let toolbar_rect = RectF::new(0.0, 0.0, client_w, TOOLBAR_H);
    let sidebar_rect = RectF::new(0.0, body_y, eff_sidebar_w, body_h);
    let right_rect = RectF::new(
        eff_sidebar_w,
        body_y,
        (client_w - eff_sidebar_w).max(0.0),
        body_h,
    );
    let status_rect = RectF::new(
        0.0,
        (client_h - STATUSBAR_H).max(body_y),
        client_w,
        STATUSBAR_H,
    );

    // 1. Right workspace pane (drawn first so splitter and sidebar chrome sit cleanly on top).
    match ctrl.right_pane() {
        RightPaneView::Welcome => {
            render_welcome_pane(canvas, palette, pointer, right_rect, &mut layout);
        }
        RightPaneView::Summary(summary) => {
            render_summary_pane(
                canvas,
                ctrl,
                palette,
                pointer,
                right_rect,
                &summary,
                &mut layout,
            );
        }
        RightPaneView::Display(disp) => {
            render_display_placeholder(canvas, palette, right_rect, &disp, &mut layout);
        }
    }

    // 2. Left VM Library sidebar.
    let rows = ctrl.sidebar_rows();
    render_sidebar(
        canvas,
        palette,
        pointer,
        sidebar_rect,
        &rows,
        ctrl.running_count(),
        ctrl.search_query(),
        &mut layout,
    );

    // 3. Top context-sensitive Command Bar.
    let items = ctrl.toolbar_items();
    render_toolbar(
        canvas,
        palette,
        pointer,
        toolbar_rect,
        &items,
        ctrl.running_count(),
        &mut layout,
    );

    // 4. Bottom 86Box-style status bar.
    let status = ctrl.status_bar();
    render_status_bar(canvas, palette, pointer, status_rect, &status, &mut layout);

    // 5. Draggable splitter hit strip between sidebar and right workspace.
    let splitter_rect = RectF::new(
        eff_sidebar_w - SPLITTER_HIT_W * 0.5,
        body_y,
        SPLITTER_HIT_W,
        body_h,
    );
    let splitter_hot =
        pointer.dragging_splitter || matches!(pointer.hovered, Some(HitTarget::Splitter));
    if splitter_hot {
        canvas.fill_rect(
            RectF::new(eff_sidebar_w - 1.0, body_y, 2.0, body_h),
            palette.accent.d2d_alpha(0.75),
        );
    }
    layout.hits.push(HitRegion {
        rect: splitter_rect,
        target: HitTarget::Splitter,
        enabled: true,
        hand_cursor: false,
        resize_cursor: true,
        tooltip: None,
    });

    layout
}

fn render_toolbar(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    items: &[ToolbarItem],
    running_count: usize,
    layout: &mut FrameLayout,
) {
    canvas.fill_rect(rect, palette.bg_sidebar.d2d());
    canvas.draw_line(
        rect.x,
        rect.bottom() - 0.5,
        rect.right(),
        rect.bottom() - 0.5,
        1.0,
        palette.border.d2d(),
    );

    let mut x = rect.x + 10.0;
    let btn_h = 28.0;
    let btn_y = rect.y + (rect.h - btn_h) * 0.5;
    let mut prev_cmd: Option<CommandId> = None;

    for item in items {
        if let Some(prev) = prev_cmd
            && toolbar_group(prev) != toolbar_group(item.command)
        {
            x += 4.0;
            canvas.draw_line(
                x,
                btn_y + 5.0,
                x,
                btn_y + btn_h - 5.0,
                1.0,
                palette.border.d2d(),
            );
            x += 9.0;
        }
        prev_cmd = Some(item.command);

        let enabled = item.state.enabled.is_enabled();
        let has_dropdown = !item.dropdown.is_empty();
        let main_w = 32.0;
        let drop_w = if has_dropdown { 16.0 } else { 0.0 };
        let total_w = main_w + drop_w;

        if x + total_w > rect.right() - 12.0 {
            break;
        }

        let main_rect = RectF::new(x, btn_y, main_w, btn_h);
        let full_rect = RectF::new(x, btn_y, total_w, btn_h);
        let main_target = HitTarget::Command(item.command);
        let drop_target = HitTarget::CommandDropdown {
            anchor_cmd: item.command,
            commands: item.dropdown.clone(),
        };

        let main_hot = enabled && pointer.hovered.as_ref() == Some(&main_target);
        let main_down = enabled && pointer.pressed.as_ref() == Some(&main_target);
        let drop_hot = enabled && has_dropdown && pointer.hovered.as_ref() == Some(&drop_target);
        let drop_down = enabled && has_dropdown && pointer.pressed.as_ref() == Some(&drop_target);

        let (bg, border, fg) = toolbar_icon_colors(
            palette,
            item.primary,
            item.destructive,
            enabled,
            main_hot || drop_hot,
            main_down || drop_down,
        );

        if let Some(fill) = bg {
            canvas.fill_rounded_rect(full_rect, 4.0, fill.d2d());
        }
        if let Some(b) = border {
            canvas.stroke_rounded_rect(full_rect, 4.0, 1.0, b.d2d());
        }

        // Subtle divider and active half highlight on split icon buttons.
        if has_dropdown && enabled && (item.primary || main_hot || drop_hot) {
            if drop_hot && !main_hot {
                let d_rect = RectF::new(x + main_w, btn_y, drop_w, btn_h);
                let overlay = if item.primary {
                    palette.accent_hover
                } else {
                    palette.bg_hover
                };
                canvas.fill_rounded_rect(d_rect, 4.0, overlay.d2d());
            }
            let sep_color = if item.primary {
                palette.accent_text.d2d_alpha(0.30)
            } else {
                palette.border.d2d()
            };
            canvas.draw_line(
                x + main_w,
                btn_y + 5.0,
                x + main_w,
                btn_y + btn_h - 5.0,
                1.0,
                sep_color,
            );
        }

        canvas.draw_text(
            command_icon(item.command),
            main_rect,
            TextStyle::Icon,
            TextAlign::Center,
            true,
            fg.d2d(),
        );

        layout.hits.push(HitRegion {
            rect: main_rect,
            target: main_target,
            enabled,
            hand_cursor: enabled,
            resize_cursor: false,
            tooltip: Some(command_tooltip(item.command, item.label)),
        });

        if has_dropdown {
            let drop_rect = RectF::new(x + main_w, btn_y, drop_w, btn_h);
            canvas.draw_text(
                "\u{E70D}",
                drop_rect,
                TextStyle::IconSmall,
                TextAlign::Center,
                true,
                fg.d2d(),
            );
            layout.hits.push(HitRegion {
                rect: drop_rect,
                target: drop_target,
                enabled,
                hand_cursor: enabled,
                resize_cursor: false,
                tooltip: Some(format!("{} Options", item.label)),
            });
        }

        x += total_w + 4.0;
    }

    // Right-aligned live running indicator pill when at least one VM is running.
    if running_count > 0 {
        let badge_text = if running_count == 1 {
            "1 Running".to_owned()
        } else {
            format!("{running_count} Running")
        };
        let bw = canvas.measure_text_width(&badge_text, TextStyle::Caption) + 28.0;
        if rect.right() - bw - 12.0 > x + 12.0 {
            let b_rect = RectF::new(
                rect.right() - bw - 12.0,
                rect.y + (rect.h - 22.0) * 0.5,
                bw,
                22.0,
            );
            canvas.fill_rounded_rect(b_rect, 11.0, palette.bg_control.d2d());
            canvas.stroke_rounded_rect(b_rect, 11.0, 1.0, palette.border.d2d());
            canvas.fill_circle(b_rect.x + 11.0, b_rect.y + 11.0, 3.5, palette.running.d2d());
            canvas.draw_text(
                &badge_text,
                RectF::new(b_rect.x + 19.0, b_rect.y, b_rect.w - 24.0, b_rect.h),
                TextStyle::Caption,
                TextAlign::Left,
                true,
                palette.text_secondary.d2d(),
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn render_sidebar(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    rows: &[SidebarRow],
    running_count: usize,
    search_query: &str,
    layout: &mut FrameLayout,
) {
    canvas.fill_rect(rect, palette.bg_sidebar.d2d());
    canvas.draw_line(
        rect.right() - 0.5,
        rect.y,
        rect.right() - 0.5,
        rect.bottom(),
        1.0,
        palette.border.d2d(),
    );

    // Search box + "+" New Machine button row.
    let pad = 10.0;
    let top_y = rect.y + 10.0;
    let ctrl_h = 28.0;
    let add_w = 28.0;
    let search_w = (rect.w - pad * 2.0 - add_w - 6.0).max(60.0);
    let search_box = RectF::new(rect.x + pad, top_y, search_w, ctrl_h);
    let add_rect = RectF::new(search_box.right() + 6.0, top_y, add_w, ctrl_h);

    canvas.fill_rounded_rect(search_box, 4.0, palette.bg_input.d2d());
    canvas.stroke_rounded_rect(
        search_box,
        4.0,
        1.0,
        if pointer.search_focused {
            palette.accent.d2d()
        } else {
            palette.border.d2d()
        },
    );
    if pointer.search_focused {
        canvas.draw_line(
            search_box.x + 3.0,
            search_box.bottom() - 1.0,
            search_box.right() - 3.0,
            search_box.bottom() - 1.0,
            2.0,
            palette.accent.d2d(),
        );
    }

    // Crisp vector magnifying glass inside left side of search box.
    draw_search_icon(
        canvas,
        search_box.x + 12.0,
        search_box.y + search_box.h * 0.5,
        palette.text_muted,
    );

    // Native Win32 EDIT control sits cleanly inside the search frame.
    layout.search_edit_rect = RectF::new(
        search_box.x + 24.0,
        search_box.y + 5.0,
        (search_box.w - 30.0).max(20.0),
        (search_box.h - 10.0).max(14.0),
    );

    // "+" button for New Machine.
    let add_target = HitTarget::Command(CommandId::NewMachine);
    let add_hot = pointer.hovered.as_ref() == Some(&add_target);
    let add_down = pointer.pressed.as_ref() == Some(&add_target);
    let (add_bg, add_border, add_fg) =
        button_colors(palette, false, false, true, add_hot, add_down);
    canvas.fill_rounded_rect(add_rect, 4.0, add_bg.d2d());
    if let Some(b) = add_border {
        canvas.stroke_rounded_rect(add_rect, 4.0, 1.0, b.d2d());
    }
    draw_plus_icon(
        canvas,
        add_rect.x + add_rect.w * 0.5,
        add_rect.y + add_rect.h * 0.5,
        add_fg,
    );
    layout.hits.push(HitRegion {
        rect: add_rect,
        target: add_target,
        enabled: true,
        hand_cursor: true,
        resize_cursor: false,
        tooltip: Some("New Virtual Machine (Ctrl+N)".to_owned()),
    });

    // Subtle section label above list.
    let header_y = top_y + ctrl_h + 10.0;
    canvas.draw_text(
        "LIBRARY",
        RectF::new(rect.x + 12.0, header_y, rect.w - 24.0, 16.0),
        TextStyle::Caption,
        TextAlign::Left,
        true,
        palette.text_muted.d2d(),
    );

    // VM list area.
    let footer_h = 28.0;
    let list_top = header_y + 20.0;
    let list_bottom = (rect.bottom() - footer_h).max(list_top);

    if rows.is_empty() {
        let msg = if search_query.trim().is_empty() {
            "No virtual machines yet"
        } else {
            "No matching machines"
        };
        canvas.draw_text(
            msg,
            RectF::new(rect.x + 14.0, list_top + 16.0, rect.w - 28.0, 22.0),
            TextStyle::Caption,
            TextAlign::Center,
            true,
            palette.text_muted.d2d(),
        );
    } else {
        let row_h = 54.0;
        let mut y = list_top;
        for row in rows {
            if y + row_h > list_bottom + 4.0 {
                break;
            }
            let row_rect = RectF::new(rect.x + 6.0, y, (rect.w - 13.0).max(20.0), row_h);
            let target = HitTarget::SelectVm(row.slug.clone());
            let hot = pointer.hovered.as_ref() == Some(&target);

            if row.selected {
                canvas.fill_rounded_rect(row_rect, 5.0, palette.bg_selected.d2d());
                // Windows 11 Fluent left accent indicator pill.
                let pill = RectF::new(row_rect.x + 1.0, row_rect.y + 15.0, 3.0, 24.0);
                canvas.fill_rounded_rect(pill, 1.5, palette.accent.d2d());
            } else if hot {
                canvas.fill_rounded_rect(row_rect, 5.0, palette.bg_hover.d2d());
            }

            // State indicator dot.
            let dot_color = state_dot_color(palette, row.state);
            let dot_cx = row_rect.x + 15.0;
            let dot_cy = row_rect.y + 20.0;
            canvas.fill_circle(dot_cx, dot_cy, 4.0, dot_color.d2d());

            // Line 1: VM Name.
            let text_x = row_rect.x + 26.0;
            let text_w = (row_rect.w - 34.0).max(20.0);
            canvas.draw_text(
                &row.name,
                RectF::new(text_x, row_rect.y + 9.0, text_w, 20.0),
                TextStyle::BodyMedium,
                TextAlign::Left,
                true,
                palette.text_primary.d2d(),
            );

            // Line 2: Active detail (if running/paused) or hardware subtitle.
            let sub = row.active_detail.as_deref().unwrap_or(&row.subtitle);
            let sub_color = if row.active_detail.is_some() {
                palette.accent
            } else {
                palette.text_secondary
            };
            canvas.draw_text(
                sub,
                RectF::new(text_x, row_rect.y + 29.0, text_w, 16.0),
                TextStyle::Caption,
                TextAlign::Left,
                true,
                sub_color.d2d(),
            );

            layout.hits.push(HitRegion {
                rect: row_rect,
                target,
                enabled: true,
                hand_cursor: true,
                resize_cursor: false,
                tooltip: None,
            });
            y += row_h + 3.0;
        }
    }

    // Sidebar bottom count footer.
    let footer_rect = RectF::new(rect.x, list_bottom, rect.w - 1.0, footer_h);
    canvas.draw_line(
        footer_rect.x + 10.0,
        footer_rect.y + 0.5,
        footer_rect.right() - 10.0,
        footer_rect.y + 0.5,
        1.0,
        palette.border.d2d(),
    );
    let count_label = match (rows.len(), running_count) {
        (0, _) => "0 machines".to_owned(),
        (1, 0) => "1 machine".to_owned(),
        (n, 0) => format!("{n} machines"),
        (1, r) => format!("1 machine · {r} running"),
        (n, r) => format!("{n} machines · {r} running"),
    };
    canvas.draw_text(
        &count_label,
        RectF::new(
            footer_rect.x + 12.0,
            footer_rect.y,
            footer_rect.w - 24.0,
            footer_rect.h,
        ),
        TextStyle::Caption,
        TextAlign::Left,
        true,
        palette.text_muted.d2d(),
    );
}

fn render_welcome_pane(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    layout: &mut FrameLayout,
) {
    canvas.fill_rect(rect, palette.bg_canvas.d2d());

    let card_w = (rect.w - 64.0).clamp(280.0, 440.0);
    let card_h = 224.0;
    let card = RectF::new(
        rect.x + (rect.w - card_w) * 0.5,
        rect.y + ((rect.h - card_h) * 0.45).max(24.0),
        card_w,
        card_h,
    );

    canvas.fill_rounded_rect(card, 10.0, palette.bg_card.d2d());
    canvas.stroke_rounded_rect(card, 10.0, 1.0, palette.border.d2d());

    // Geometric classic Mac monitor emblem.
    draw_mac_emblem(canvas, palette, card.x + card.w * 0.5, card.y + 52.0);

    canvas.draw_text(
        "RustyPPC",
        RectF::new(card.x + 24.0, card.y + 92.0, card.w - 48.0, 30.0),
        TextStyle::PageTitle,
        TextAlign::Center,
        true,
        palette.text_primary.d2d(),
    );
    canvas.draw_text(
        "PowerPC Macintosh Emulator",
        RectF::new(card.x + 24.0, card.y + 124.0, card.w - 48.0, 22.0),
        TextStyle::Body,
        TextAlign::Center,
        true,
        palette.text_secondary.d2d(),
    );

    // Primary CTA button.
    let btn_w = 196.0;
    let btn_h = 34.0;
    let btn_rect = RectF::new(
        card.x + (card.w - btn_w) * 0.5,
        card.y + 162.0,
        btn_w,
        btn_h,
    );
    draw_action_button(
        canvas,
        palette,
        pointer,
        btn_rect,
        "New Virtual Machine",
        CommandId::NewMachine,
        true,
        false,
        true,
        layout,
    );
}

#[allow(clippy::too_many_arguments)]
fn render_summary_pane(
    canvas: &mut D2dCanvas,
    ctrl: &AppController,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    summary: &MachineSummary,
    layout: &mut FrameLayout,
) {
    canvas.fill_rect(rect, palette.bg_canvas.d2d());

    let pad = 24.0;
    let content_w = (rect.w - pad * 2.0).clamp(320.0, 880.0);
    let content_x = rect.x + (rect.w - content_w) * 0.5;
    let mut y = rect.y + 20.0;

    // ── Header: VM Title, Board Family, Status Pill ──
    let pill_w = 96.0;
    let title_w = (content_w - pill_w - 12.0).max(160.0);
    canvas.draw_text(
        &summary.name,
        RectF::new(content_x, y, title_w, 28.0),
        TextStyle::PageTitle,
        TextAlign::Left,
        true,
        palette.text_primary.d2d(),
    );
    let subtitle = format!("{} · {}", summary.machine_name, summary.family_label);
    canvas.draw_text(
        &subtitle,
        RectF::new(content_x, y + 30.0, title_w, 20.0),
        TextStyle::Body,
        TextAlign::Left,
        true,
        palette.text_secondary.d2d(),
    );

    let pill = RectF::new(content_x + content_w - pill_w, y + 6.0, pill_w, 24.0);
    canvas.fill_rounded_rect(pill, 12.0, palette.bg_card.d2d());
    canvas.stroke_rounded_rect(pill, 12.0, 1.0, palette.border.d2d());
    canvas.fill_circle(pill.x + 12.0, pill.y + 12.0, 3.5, palette.stopped.d2d());
    canvas.draw_text(
        "Powered Off",
        RectF::new(pill.x + 20.0, pill.y, pill.w - 24.0, pill.h),
        TextStyle::Caption,
        TextAlign::Left,
        true,
        palette.text_secondary.d2d(),
    );

    y += 64.0;

    // ── Top Hero Row: Preview & Power Controls (Left) + Firmware/State & Notes (Right) ──
    let gap = 16.0;
    let two_col = content_w >= 620.0;
    let hero_h = 264.0;

    let left_w = if two_col {
        (content_w - gap) * 0.56
    } else {
        content_w
    };
    let preview_card = RectF::new(content_x, y, left_w, hero_h);
    render_preview_card(
        canvas,
        ctrl,
        palette,
        pointer,
        preview_card,
        summary,
        layout,
    );

    if two_col {
        let right_x = content_x + left_w + gap;
        let right_w = content_w - left_w - gap;
        let fw_h = 158.0;
        let fw_card = RectF::new(right_x, y, right_w, fw_h);
        render_firmware_card(canvas, palette, pointer, fw_card, summary, layout);

        let notes_y = y + fw_h + 12.0;
        let notes_h = (hero_h - fw_h - 12.0).max(76.0);
        let notes_card = RectF::new(right_x, notes_y, right_w, notes_h);
        render_notes_card(canvas, palette, notes_card, summary);
        y += hero_h + gap;
    } else {
        y += hero_h + gap;
        let fw_card = RectF::new(content_x, y, content_w, 154.0);
        render_firmware_card(canvas, palette, pointer, fw_card, summary, layout);
        y += 154.0 + gap;
    }

    // ── Bottom Full-Width Hardware Configuration Card ──
    let hw_h = (rect.bottom() - y - 16.0).clamp(156.0, 184.0);
    if y + 110.0 <= rect.bottom() {
        let hw_card = RectF::new(content_x, y, content_w, hw_h);
        render_hardware_card(canvas, palette, pointer, hw_card, summary, layout);
    }
}

fn render_preview_card(
    canvas: &mut D2dCanvas,
    ctrl: &AppController,
    palette: &WinPalette,
    pointer: &PointerState,
    card: RectF,
    summary: &MachineSummary,
    layout: &mut FrameLayout,
) {
    canvas.fill_rounded_rect(card, 8.0, palette.bg_card.d2d());
    canvas.stroke_rounded_rect(card, 8.0, 1.0, palette.border.d2d());

    // 4:3 CRT preview viewport.
    let pad = 14.0;
    let action_area_h = 46.0;
    let avail_w = (card.w - pad * 2.0).max(80.0);
    let avail_h = (card.h - pad * 2.0 - action_area_h).max(80.0);
    let mut screen_h = avail_h;
    let mut screen_w = screen_h * (4.0 / 3.0);
    if screen_w > avail_w {
        screen_w = avail_w;
        screen_h = screen_w * 0.75;
    }
    let screen = RectF::new(
        card.x + (card.w - screen_w) * 0.5,
        card.y + pad + (avail_h - screen_h) * 0.5,
        screen_w,
        screen_h,
    );

    let bezel_bg = if palette.is_dark {
        Rgb::new(16, 16, 18)
    } else {
        Rgb::new(26, 28, 32)
    };
    canvas.fill_rounded_rect(screen, 5.0, bezel_bg.d2d());
    canvas.stroke_rounded_rect(screen, 5.0, 1.0, palette.border_strong.d2d());

    let drew_png = summary
        .preview_png
        .as_deref()
        .is_some_and(|p| canvas.draw_cached_png(p, screen.inset(2.0, 2.0)));

    if !drew_png {
        draw_mac_emblem(
            canvas,
            palette,
            screen.x + screen.w * 0.5,
            screen.y + screen.h * 0.43,
        );
        canvas.draw_text(
            "Display Off",
            RectF::new(
                screen.x + 12.0,
                screen.y + screen.h * 0.64,
                screen.w - 24.0,
                20.0,
            ),
            TextStyle::Caption,
            TextAlign::Center,
            true,
            Rgb::new(150, 154, 162).d2d(),
        );
    }

    // Centered Power On + Boot to Open Firmware buttons beneath preview.
    let power_on_enabled = ctrl.command_state(CommandId::PowerOn).enabled.is_enabled();
    let of_enabled = ctrl
        .command_state(CommandId::BootToOpenFirmware)
        .enabled
        .is_enabled();

    let btn_y = card.bottom() - 44.0;
    let btn_h = 30.0;
    let p_w = 112.0;
    let of_w = 164.0;
    let total_w = p_w + 10.0 + of_w;
    let start_x = card.x + (card.w - total_w).max(16.0) * 0.5;

    let p_rect = RectF::new(start_x, btn_y, p_w, btn_h);
    draw_action_button(
        canvas,
        palette,
        pointer,
        p_rect,
        "Power On",
        CommandId::PowerOn,
        true,
        false,
        power_on_enabled,
        layout,
    );

    if start_x + total_w <= card.right() - 8.0 {
        let of_rect = RectF::new(start_x + p_w + 10.0, btn_y, of_w, btn_h);
        draw_action_button(
            canvas,
            palette,
            pointer,
            of_rect,
            "Boot to Open Firmware",
            CommandId::BootToOpenFirmware,
            false,
            false,
            of_enabled,
            layout,
        );
    }
}

fn render_firmware_card(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    card: RectF,
    summary: &MachineSummary,
    layout: &mut FrameLayout,
) {
    canvas.fill_rounded_rect(card, 8.0, palette.bg_card.d2d());
    canvas.stroke_rounded_rect(card, 8.0, 1.0, palette.border.d2d());

    let x = card.x + 16.0;
    let w = (card.w - 32.0).max(80.0);
    canvas.draw_text(
        "Firmware & State",
        RectF::new(x, card.y + 12.0, w, 20.0),
        TextStyle::SectionTitle,
        TextAlign::Left,
        true,
        palette.text_primary.d2d(),
    );

    // ROM health status line with colored dot.
    let rom_y = card.y + 42.0;
    let tone_rgb = tone_color(palette, summary.rom_tone);
    canvas.fill_circle(x + 4.0, rom_y + 9.0, 3.5, tone_rgb.d2d());
    canvas.draw_text(
        &summary.rom_display,
        RectF::new(x + 14.0, rom_y, w - 14.0, 18.0),
        TextStyle::Mono,
        TextAlign::Left,
        true,
        palette.text_primary.d2d(),
    );
    canvas.draw_text(
        &summary.rom_status_text,
        RectF::new(x + 14.0, rom_y + 18.0, w - 14.0, 16.0),
        TextStyle::Caption,
        TextAlign::Left,
        true,
        tone_rgb.d2d(),
    );

    // Key-value lines for NVRAM, PRAM, Snapshots.
    let kv_y = rom_y + 44.0;
    draw_kv_row(canvas, palette, x, kv_y, w, "NVRAM", &summary.nvram_summary);
    draw_kv_row(
        canvas,
        palette,
        x,
        kv_y + 22.0,
        w,
        "PRAM",
        &summary.pram_summary,
    );

    let snap_val = if summary.snapshot_count == 1 {
        "1 saved".to_owned()
    } else {
        format!("{} saved", summary.snapshot_count)
    };
    draw_kv_row(
        canvas,
        palette,
        x,
        kv_y + 44.0,
        w - 68.0,
        "Snapshots",
        &snap_val,
    );

    let mgr_rect = RectF::new(card.right() - 78.0, kv_y + 42.0, 64.0, 20.0);
    let mgr_target = HitTarget::Command(CommandId::OpenSnapshots);
    let mgr_hot = pointer.hovered.as_ref() == Some(&mgr_target);
    canvas.draw_text(
        "Manage...",
        mgr_rect,
        TextStyle::Caption,
        TextAlign::Right,
        true,
        if mgr_hot {
            palette.accent_hover.d2d()
        } else {
            palette.accent.d2d()
        },
    );
    layout.hits.push(HitRegion {
        rect: mgr_rect,
        target: mgr_target,
        enabled: true,
        hand_cursor: true,
        resize_cursor: false,
        tooltip: Some("Open Snapshot Manager".to_owned()),
    });
}

fn render_notes_card(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    card: RectF,
    summary: &MachineSummary,
) {
    canvas.fill_rounded_rect(card, 8.0, palette.bg_card.d2d());
    canvas.stroke_rounded_rect(card, 8.0, 1.0, palette.border.d2d());

    let x = card.x + 16.0;
    let w = (card.w - 32.0).max(80.0);
    canvas.draw_text(
        "Notes",
        RectF::new(x, card.y + 10.0, w, 20.0),
        TextStyle::SectionTitle,
        TextAlign::Left,
        true,
        palette.text_primary.d2d(),
    );

    let (text, color) = if summary.notes.trim().is_empty() {
        ("No notes. Edit in Machine Settings.", palette.text_muted)
    } else {
        (summary.notes.as_str(), palette.text_secondary)
    };
    canvas.draw_text(
        text,
        RectF::new(x, card.y + 34.0, w, (card.h - 44.0).max(18.0)),
        TextStyle::BodyWrap,
        TextAlign::Left,
        false,
        color.d2d(),
    );
}

fn render_hardware_card(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    card: RectF,
    summary: &MachineSummary,
    layout: &mut FrameLayout,
) {
    canvas.fill_rounded_rect(card, 8.0, palette.bg_card.d2d());
    canvas.stroke_rounded_rect(card, 8.0, 1.0, palette.border.d2d());

    let x = card.x + 16.0;
    let w = (card.w - 32.0).max(120.0);

    // Header row + Edit Settings button.
    canvas.draw_text(
        "Hardware Configuration",
        RectF::new(x, card.y + 12.0, w - 120.0, 24.0),
        TextStyle::SectionTitle,
        TextAlign::Left,
        true,
        palette.text_primary.d2d(),
    );

    let edit_rect = RectF::new(card.right() - 124.0, card.y + 10.0, 108.0, 26.0);
    draw_action_button(
        canvas,
        palette,
        pointer,
        edit_rect,
        "Edit Settings...",
        CommandId::OpenSettings,
        false,
        false,
        true,
        layout,
    );

    canvas.draw_line(
        x,
        card.y + 44.0,
        card.right() - 16.0,
        card.y + 44.0,
        1.0,
        palette.border.d2d(),
    );

    // Two-column spec grid + visual DIMM slot strip.
    let col_gap = 28.0;
    let col_w = ((w - col_gap) * 0.5).max(120.0);
    let col2_x = x + col_w + col_gap;
    let row0 = card.y + 56.0;
    let step = 28.0;

    draw_kv_row(
        canvas,
        palette,
        x,
        row0,
        col_w,
        "Machine",
        &summary.machine_name,
    );
    draw_kv_row(
        canvas,
        palette,
        x,
        row0 + step,
        col_w,
        "Processor",
        &summary.cpu_model,
    );
    draw_kv_row(
        canvas,
        palette,
        x,
        row0 + step * 2.0,
        col_w,
        "Memory",
        &format!("{} MiB SDRAM", summary.ram_mib),
    );

    draw_kv_row(
        canvas,
        palette,
        col2_x,
        row0,
        col_w,
        "Board ID",
        &summary.machine_id,
    );
    draw_kv_row(
        canvas,
        palette,
        col2_x,
        row0 + step,
        col_w,
        "Serial Port A",
        &summary.serial_summary,
    );
    draw_kv_row(
        canvas,
        palette,
        col2_x,
        row0 + step * 2.0,
        col_w,
        "Display",
        "Integrated Video (Mach64)",
    );

    // DIMM slot visualizer strip along bottom of Hardware card.
    let dimm_y = row0 + step * 3.0 + 4.0;
    if dimm_y + 24.0 <= card.bottom() - 8.0 && summary.dimm_slots > 0 {
        canvas.draw_text(
            "DIMM Slots",
            RectF::new(x, dimm_y, 84.0, 22.0),
            TextStyle::Caption,
            TextAlign::Left,
            true,
            palette.text_muted.d2d(),
        );
        let slots = summary.dimm_slots.min(8);
        let strip_x = x + 92.0;
        let slot_gap = 8.0;
        let slot_w = (((w - 92.0) - slot_gap * ((slots.saturating_sub(1)) as f32))
            / (slots as f32))
            .clamp(68.0, 128.0);

        for i in 0..slots {
            let mib = summary.dimm_mib.get(i).copied().unwrap_or(0);
            let s_rect = RectF::new(
                strip_x + (i as f32) * (slot_w + slot_gap),
                dimm_y,
                slot_w,
                22.0,
            );
            if mib > 0 {
                canvas.fill_rounded_rect(s_rect, 4.0, palette.accent.d2d_alpha(0.16));
                canvas.stroke_rounded_rect(s_rect, 4.0, 1.0, palette.accent.d2d_alpha(0.65));
                canvas.draw_text(
                    &format!("Slot {i}: {mib} MiB"),
                    s_rect,
                    TextStyle::MonoSmall,
                    TextAlign::Center,
                    true,
                    palette.text_primary.d2d(),
                );
            } else {
                canvas.fill_rounded_rect(s_rect, 4.0, palette.bg_control.d2d());
                canvas.stroke_rounded_rect(s_rect, 4.0, 1.0, palette.border.d2d());
                canvas.draw_text(
                    &format!("Slot {i}: Empty"),
                    s_rect,
                    TextStyle::MonoSmall,
                    TextAlign::Center,
                    true,
                    palette.text_muted.d2d(),
                );
            }
        }
    }
}

fn render_display_placeholder(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    rect: RectF,
    disp: &LiveDisplayModel,
    layout: &mut FrameLayout,
) {
    canvas.fill_rect(rect, Rgb::new(12, 12, 14).d2d());
    layout.display_rect = Some(rect);
    layout.hits.push(HitRegion {
        rect,
        target: HitTarget::DisplayArea,
        enabled: true,
        hand_cursor: false,
        resize_cursor: false,
        tooltip: None,
    });

    let msg = format!(
        "{} — {} ({}.{} MIPS)",
        disp.name,
        disp.state,
        disp.mips_x10 / 10,
        disp.mips_x10 % 10
    );
    canvas.draw_text(
        &msg,
        RectF::new(
            rect.x + 24.0,
            rect.y + rect.h * 0.5 - 24.0,
            rect.w - 48.0,
            24.0,
        ),
        TextStyle::SectionTitle,
        TextAlign::Center,
        true,
        Rgb::new(225, 228, 232).d2d(),
    );
    let sub = if let Some((w, h)) = disp.resolution {
        format!("Guest video active ({w}x{h}).")
    } else {
        "Waiting for guest video signal...".to_owned()
    };
    canvas.draw_text(
        &sub,
        RectF::new(
            rect.x + 24.0,
            rect.y + rect.h * 0.5 + 4.0,
            rect.w - 48.0,
            20.0,
        ),
        TextStyle::Caption,
        TextAlign::Center,
        true,
        palette.text_secondary.d2d(),
    );
}

fn render_status_bar(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    status: &StatusBarModel,
    layout: &mut FrameLayout,
) {
    canvas.fill_rect(rect, palette.bg_sidebar.d2d());
    canvas.draw_line(
        rect.x,
        rect.y + 0.5,
        rect.right(),
        rect.y + 0.5,
        1.0,
        palette.border.d2d(),
    );

    // Right-aligned 86Box-style LED cluster.
    let led_w = 46.0;
    let led_h = 18.0;
    let led_gap = 5.0;
    let led_y = rect.y + (rect.h - led_h) * 0.5;
    let mut led_right = rect.right() - 10.0;

    for led in status.leds.iter().rev() {
        let led_rect = RectF::new(led_right - led_w, led_y, led_w, led_h);
        let clickable = led.on_click.is_some();
        let target = led.on_click.map(HitTarget::Command);
        let hot = target
            .as_ref()
            .is_some_and(|t| pointer.hovered.as_ref() == Some(t));

        let bg = if hot {
            palette.bg_hover
        } else {
            palette.bg_control
        };
        canvas.fill_rounded_rect(led_rect, 3.0, bg.d2d());
        canvas.stroke_rounded_rect(
            led_rect,
            3.0,
            1.0,
            if led.active {
                tone_color(palette, led.tone).d2d_alpha(0.70)
            } else {
                palette.border.d2d()
            },
        );

        let dot_color = if led.active {
            tone_color(palette, led.tone)
        } else if palette.is_dark {
            Rgb::new(72, 72, 76)
        } else {
            Rgb::new(186, 188, 192)
        };
        let cx = led_rect.x + 9.0;
        let cy = led_rect.y + led_rect.h * 0.5;
        if led.active {
            canvas.fill_circle(cx, cy, 4.5, dot_color.d2d_alpha(0.28));
        }
        canvas.fill_circle(cx, cy, 2.7, dot_color.d2d());

        canvas.draw_text(
            led.label,
            RectF::new(led_rect.x + 15.0, led_rect.y, led_rect.w - 17.0, led_rect.h),
            TextStyle::MonoSmall,
            TextAlign::Center,
            true,
            if led.active {
                palette.text_primary.d2d()
            } else {
                palette.text_muted.d2d()
            },
        );

        let hit_target = target.unwrap_or(HitTarget::StatusIndicator(led.label));
        layout.hits.push(HitRegion {
            rect: led_rect,
            target: hit_target,
            enabled: clickable,
            hand_cursor: clickable,
            resize_cursor: false,
            tooltip: Some(led.tooltip.clone()),
        });
        led_right -= led_w + led_gap;
    }

    // Left-aligned VM state & telemetry text.
    let left_limit = (led_right - 16.0).max(rect.x + 120.0);
    let mut x = rect.x + 12.0;

    let dot = state_dot_color(palette, status.state);
    canvas.fill_circle(x + 4.0, rect.y + rect.h * 0.5, 3.5, dot.d2d());
    x += 14.0;

    let left_text = match status.state {
        Some(st) if st != VmState::Stopped => {
            let res = status
                .resolution
                .map_or_else(|| "No Signal".to_owned(), |(w, h)| format!("{w}x{h}"));
            let mut line = format!(
                "{st}  ·  {res}  ·  {}.{} FPS  ·  {}%  ·  {}.{} MIPS",
                status.fps_x10 / 10,
                status.fps_x10 % 10,
                status.speed_percent,
                status.mips_x10 / 10,
                status.mips_x10 % 10,
            );
            if status.captured {
                line.push_str("  ·  Captured (Ctrl+Alt+G to release)");
            }
            line
        }
        Some(_) => format!("Stopped  ·  {}", status.message),
        None => status.message.clone(),
    };

    canvas.draw_text(
        &left_text,
        RectF::new(x, rect.y, (left_limit - x).max(20.0), rect.h),
        TextStyle::Caption,
        TextAlign::Left,
        true,
        palette.text_secondary.d2d(),
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_action_button(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    label: &str,
    cmd: CommandId,
    primary: bool,
    destructive: bool,
    enabled: bool,
    layout: &mut FrameLayout,
) {
    let target = HitTarget::Command(cmd);
    let hot = enabled && pointer.hovered.as_ref() == Some(&target);
    let down = enabled && pointer.pressed.as_ref() == Some(&target);
    let (bg, border, fg) = button_colors(palette, primary, destructive, enabled, hot, down);

    canvas.fill_rounded_rect(rect, 4.0, bg.d2d());
    if let Some(b) = border {
        canvas.stroke_rounded_rect(rect, 4.0, 1.0, b.d2d());
    }
    canvas.draw_text(
        label,
        rect,
        TextStyle::BodyMedium,
        TextAlign::Center,
        true,
        fg.d2d(),
    );
    layout.hits.push(HitRegion {
        rect,
        target,
        enabled,
        hand_cursor: enabled,
        resize_cursor: false,
        tooltip: None,
    });
}

fn draw_kv_row(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    x: f32,
    y: f32,
    w: f32,
    key: &str,
    val: &str,
) {
    let key_w = 92.0;
    canvas.draw_text(
        key,
        RectF::new(x, y, key_w, 18.0),
        TextStyle::Caption,
        TextAlign::Left,
        true,
        palette.text_muted.d2d(),
    );
    canvas.draw_text(
        val,
        RectF::new(x + key_w, y, (w - key_w).max(20.0), 18.0),
        TextStyle::Body,
        TextAlign::Left,
        true,
        palette.text_primary.d2d(),
    );
}

fn button_colors(
    palette: &WinPalette,
    primary: bool,
    destructive: bool,
    enabled: bool,
    hot: bool,
    down: bool,
) -> (Rgb, Option<Rgb>, Rgb) {
    if !enabled {
        return (palette.bg_control, Some(palette.border), palette.text_muted);
    }
    if primary {
        let bg = if down {
            palette.accent_pressed
        } else if hot {
            palette.accent_hover
        } else {
            palette.accent
        };
        return (bg, None, palette.accent_text);
    }
    if destructive && (hot || down) {
        let bg = if down {
            palette.danger_border.lerp(palette.bg_control, 0.55)
        } else {
            palette.danger_border.lerp(palette.bg_control, 0.78)
        };
        return (bg, Some(palette.danger_border), palette.faulted);
    }
    let bg = if down {
        palette.bg_pressed
    } else if hot {
        palette.bg_hover
    } else {
        palette.bg_control
    };
    (bg, Some(palette.border_strong), palette.text_primary)
}

fn state_dot_color(palette: &WinPalette, state: Option<VmState>) -> Rgb {
    match state {
        Some(VmState::Running) => palette.running,
        Some(VmState::Paused | VmState::Saving { .. } | VmState::Restoring) => palette.paused,
        Some(VmState::Faulted) => palette.faulted,
        Some(VmState::Stopped) | None => palette.stopped,
    }
}

fn tone_color(palette: &WinPalette, tone: StatusTone) -> Rgb {
    match tone {
        StatusTone::Ok => palette.running,
        StatusTone::Warn => palette.paused,
        StatusTone::Error => palette.faulted,
        StatusTone::Neutral => palette.text_secondary,
    }
}

fn toolbar_group(cmd: CommandId) -> u8 {
    match cmd {
        CommandId::NewMachine
        | CommandId::PowerOn
        | CommandId::BootToOpenFirmware
        | CommandId::Pause
        | CommandId::Resume
        | CommandId::SoftReset
        | CommandId::HardReset
        | CommandId::ResetToOpenFirmware
        | CommandId::PowerOff => 0,
        CommandId::DeleteMachine => 2,
        _ => 1,
    }
}

fn command_icon(cmd: CommandId) -> &'static str {
    match cmd {
        CommandId::NewMachine => "\u{E710}",                  // Add (+)
        CommandId::PowerOn | CommandId::Resume => "\u{E768}", // Play
        CommandId::Pause => "\u{E769}",                       // Pause
        CommandId::SoftReset | CommandId::HardReset | CommandId::ResetToOpenFirmware => "\u{E72C}", // Refresh
        CommandId::PowerOff => "\u{E7E8}",          // PowerButton
        CommandId::OpenSettings => "\u{E713}",      // Settings gear
        CommandId::OpenSnapshots => "\u{E81C}",     // History / Snapshots
        CommandId::SaveSnapshot => "\u{E74E}",      // Save
        CommandId::Screenshot => "\u{E722}",        // Camera
        CommandId::DuplicateMachine => "\u{E8C8}",  // Copy / Clone
        CommandId::DeleteMachine => "\u{E74D}",     // Delete / Trash
        CommandId::OpenSerialConsole => "\u{E756}", // CommandPrompt
        _ => "\u{E712}",                            // More
    }
}

fn command_tooltip(cmd: CommandId, fallback: &'static str) -> String {
    match cmd {
        CommandId::NewMachine => "New Virtual Machine (Ctrl+N)".to_owned(),
        CommandId::OpenSettings => "Settings (Ctrl+,)".to_owned(),
        CommandId::OpenSnapshots => "Snapshot Manager".to_owned(),
        CommandId::DuplicateMachine => "Clone Virtual Machine".to_owned(),
        CommandId::DeleteMachine => "Delete Virtual Machine".to_owned(),
        CommandId::Screenshot => "Save Screenshot".to_owned(),
        _ => fallback.to_owned(),
    }
}

fn toolbar_icon_colors(
    palette: &WinPalette,
    primary: bool,
    destructive: bool,
    enabled: bool,
    hot: bool,
    down: bool,
) -> (Option<Rgb>, Option<Rgb>, Rgb) {
    if !enabled {
        return (None, None, palette.text_muted);
    }
    if primary {
        let bg = if down {
            palette.accent_pressed
        } else if hot {
            palette.accent_hover
        } else {
            palette.accent
        };
        return (Some(bg), None, palette.accent_text);
    }
    if destructive && (hot || down) {
        let bg = if down {
            palette.danger_border.lerp(palette.bg_control, 0.55)
        } else {
            palette.danger_border.lerp(palette.bg_control, 0.78)
        };
        return (Some(bg), Some(palette.danger_border), palette.faulted);
    }
    if down {
        (
            Some(palette.bg_pressed),
            Some(palette.border),
            palette.text_primary,
        )
    } else if hot {
        (
            Some(palette.bg_hover),
            Some(palette.border),
            palette.text_primary,
        )
    } else {
        (None, None, palette.text_primary)
    }
}

fn draw_plus_icon(canvas: &D2dCanvas, cx: f32, cy: f32, color: Rgb) {
    let c = color.d2d();
    canvas.draw_line(cx - 5.0, cy, cx + 5.0, cy, 1.4, c);
    canvas.draw_line(cx, cy - 5.0, cx, cy + 5.0, 1.4, c);
}

fn draw_search_icon(canvas: &D2dCanvas, cx: f32, cy: f32, color: Rgb) {
    let c = color.d2d();
    // Minimal vector magnifying glass.
    canvas.stroke_rounded_rect(RectF::new(cx - 4.5, cy - 4.5, 7.5, 7.5), 3.75, 1.2, c);
    canvas.draw_line(cx + 1.8, cy + 1.8, cx + 5.0, cy + 5.0, 1.3, c);
}

fn draw_mac_emblem(canvas: &D2dCanvas, palette: &WinPalette, cx: f32, cy: f32) {
    let outer = RectF::new(cx - 22.0, cy - 22.0, 44.0, 44.0);
    canvas.fill_rounded_rect(outer, 9.0, palette.bg_control.d2d());
    canvas.stroke_rounded_rect(outer, 9.0, 1.2, palette.border_strong.d2d());

    // Inner CRT screen.
    let crt = RectF::new(cx - 14.0, cy - 14.0, 28.0, 19.0);
    canvas.fill_rounded_rect(crt, 3.0, palette.accent.d2d_alpha(0.18));
    canvas.stroke_rounded_rect(crt, 3.0, 1.2, palette.accent.d2d());

    // Floppy drive slot + power LED.
    canvas.draw_line(
        cx + 2.0,
        cy + 12.0,
        cx + 12.0,
        cy + 12.0,
        1.5,
        palette.text_muted.d2d(),
    );
    canvas.fill_circle(cx - 10.0, cy + 12.0, 1.8, palette.accent.d2d());
}
