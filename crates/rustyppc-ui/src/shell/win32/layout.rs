//! Direct2D layout, hit-testing, and painting for the main Win32 VM Manager window.
//!
//! Renders the Windows 11 Fluent Command Bar, draggable left VM Library sidebar, VMware-style
//! right workspace pane (Welcome / Stopped Machine Summary / Active Display), and bottom
//! 86Box-style status bar with clickable hardware activity LEDs.

use rustyppc_debug::trace::{TraceLevel, TraceSubsystem};
use rustyppc_ui::core::controller::{
    AppController, CommandId, LiveDisplayModel, MachineSummary, RightPaneView, SidebarRow,
    StatusBarModel, SummaryDriveKind, ToolbarItem,
};
use rustyppc_ui::core::dock::{
    DockDropPreview, DockDropTarget, DockPanelId, DockRect, DockSide, SolvedDock, SolvedDockZone,
    solve_dock,
};
use rustyppc_ui::core::forms::StatusTone;
use rustyppc_ui::core::store::SerialBackendKind;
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

/// Pointer cursor hint associated with a [`HitRegion`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CursorKind {
    #[default]
    Arrow,
    Hand,
    SizeWE,
    SizeNS,
}

/// Interactive target produced by layout for pointer hover, press, click, and context menus.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HitTarget {
    Command(CommandId),
    CommandDropdown {
        anchor_cmd: CommandId,
        commands: Vec<CommandId>,
    },
    SelectVm(String),
    InsertMediaSlot(String),
    EjectMediaSlot(String),
    Splitter,
    DisplayArea,
    StatusIndicator(&'static str),
    StatusLed {
        label: &'static str,
        cmd: CommandId,
    },
    DockSplitter(DockSide),
    DockTab {
        side: DockSide,
        panel: DockPanelId,
    },
    DockPopOut(DockPanelId),
    DockClose(DockPanelId),
    DockSerialCopy,
    DockSerialClear,
    DockTraceTogglePause,
    DockTraceClear,
    DockTraceExport,
    DockTraceCopy,
    DockTraceLevel,
    DockTraceAll,
    DockTraceNone,
    DockTraceSub(TraceSubsystem),
}

/// One clickable or hoverable rectangle in logical DIPs.
#[derive(Debug, Clone)]
pub struct HitRegion {
    pub rect: RectF,
    pub target: HitTarget,
    pub enabled: bool,
    pub cursor: CursorKind,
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
    pub dragging_dock_splitter: Option<DockSide>,
    pub pending_dock_drag: Option<(DockPanelId, f32, f32)>,
    pub dragging_dock_panel: Option<DockPanelId>,
    pub dock_drop_preview: Option<DockDropPreview>,
    pub search_focused: bool,
}

/// Layout geometry computed during each frame for positioning native child controls and hit testing.
#[derive(Debug, Default)]
pub struct FrameLayout {
    pub hits: Vec<HitRegion>,
    pub search_edit_rect: RectF,
    pub display_rect: Option<RectF>,
    pub right_workspace_rect: Option<RectF>,
    pub solved_dock: Option<SolvedDock>,
    pub docked_serial_edit_rect: Option<RectF>,
    pub docked_trace_edit_rect: Option<RectF>,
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
            render_live_display(canvas, ctrl, palette, full, disp, &mut layout);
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
            layout.right_workspace_rect = Some(right_rect);
            render_docked_display_workspace(
                canvas,
                ctrl,
                palette,
                pointer,
                right_rect,
                &disp,
                &mut layout,
            );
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
        cursor: CursorKind::SizeWE,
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
            item.state.checked,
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
            cursor: if enabled {
                CursorKind::Hand
            } else {
                CursorKind::Arrow
            },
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
                cursor: if enabled {
                    CursorKind::Hand
                } else {
                    CursorKind::Arrow
                },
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
        cursor: CursorKind::Hand,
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
                cursor: CursorKind::Hand,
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
    let content_w = (rect.w - pad * 2.0).clamp(320.0, 900.0);
    let content_x = rect.x + (rect.w - content_w) * 0.5;
    let mut y = rect.y + 20.0;

    // ── Header: VM Title, Board Family, Status Pill & Settings Action ──
    let settings_w = 118.0;
    let pill_w = 98.0;
    let right_controls_w = settings_w + 10.0 + pill_w;
    let title_w = (content_w - right_controls_w - 16.0).max(160.0);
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

    let settings_rect = RectF::new(
        content_x + content_w - settings_w,
        y + 8.0,
        settings_w,
        28.0,
    );
    draw_icon_action_button(
        canvas,
        palette,
        pointer,
        settings_rect,
        "\u{E713}",
        "VM Settings",
        CommandId::OpenVmSettings,
        false,
        true,
        layout,
    );

    let pill = RectF::new(settings_rect.x - 10.0 - pill_w, y + 10.0, pill_w, 24.0);
    canvas.fill_rounded_rect(pill, 12.0, palette.bg_card.d2d());
    canvas.stroke_rounded_rect(pill, 12.0, 1.0, palette.border.d2d());
    canvas.fill_circle(pill.x + 12.0, pill.y + 12.0, 3.5, palette.stopped.d2d());
    canvas.draw_text(
        "Powered Off",
        RectF::new(pill.x + 21.0, pill.y, pill.w - 25.0, pill.h),
        TextStyle::Caption,
        TextAlign::Left,
        true,
        palette.text_secondary.d2d(),
    );

    y += 64.0;

    // ── Top Hero Row: 4:3 Preview (Left ~42%) + Firmware & State / Notes (Right ~58%) ──
    let gap = 14.0;
    let two_col = content_w >= 640.0;
    let has_notes = !summary.notes.trim().is_empty();
    let hero_h = if has_notes { 224.0 } else { 206.0 };

    let left_w = if two_col {
        ((content_w - gap) * 0.42).clamp(248.0, 340.0)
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
        if has_notes {
            let fw_h = 132.0;
            let fw_card = RectF::new(right_x, y, right_w, fw_h);
            render_firmware_card(canvas, palette, pointer, fw_card, summary, layout);

            let notes_y = y + fw_h + 10.0;
            let notes_h = (hero_h - fw_h - 10.0).max(58.0);
            let notes_card = RectF::new(right_x, notes_y, right_w, notes_h);
            render_notes_card(canvas, palette, notes_card, summary);
        } else {
            let fw_card = RectF::new(right_x, y, right_w, hero_h);
            render_firmware_card(canvas, palette, pointer, fw_card, summary, layout);
        }
        y += hero_h + gap;
    } else {
        y += hero_h + gap;
        let fw_card = RectF::new(content_x, y, content_w, 132.0);
        render_firmware_card(canvas, palette, pointer, fw_card, summary, layout);
        y += 132.0 + gap;
        if has_notes {
            let notes_card = RectF::new(content_x, y, content_w, 72.0);
            render_notes_card(canvas, palette, notes_card, summary);
            y += 72.0 + gap;
        }
    }

    // ── Full-Width Hardware Card ──
    let hw_h = 176.0_f32;
    if y + 116.0 <= rect.bottom() {
        let clamped_hw = hw_h.min((rect.bottom() - y - 16.0).max(116.0));
        let hw_card = RectF::new(content_x, y, content_w, clamped_hw);
        render_hardware_card(canvas, palette, hw_card, summary);
        y += clamped_hw + gap;
    }

    // ── Full-Width Storage Card (directly below Hardware, displaying all attached drives) ──
    if y + 86.0 <= rect.bottom() - 8.0 {
        let cols = if content_w >= 560.0 { 2usize } else { 1usize };
        let rows = if summary.drives.is_empty() {
            1
        } else {
            summary.drives.len().div_ceil(cols)
        };
        let desired_h = 58.0 + (rows as f32) * 44.0;
        let storage_h = desired_h.min((rect.bottom() - y - 14.0).max(86.0));
        let storage_card = RectF::new(content_x, y, content_w, storage_h);
        render_storage_card(canvas, palette, pointer, storage_card, summary, layout);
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

    // 4:3 CRT preview viewport sized tightly to the card width.
    let pad = 14.0;
    let action_area_h = 46.0;
    let avail_w = (card.w - pad * 2.0).max(80.0);
    let avail_h = (card.h - pad * 2.0 - action_area_h).max(80.0);
    let mut screen_w = avail_w;
    let mut screen_h = screen_w * 0.75;
    if screen_h > avail_h {
        screen_h = avail_h;
        screen_w = screen_h * (4.0 / 3.0);
    }
    let screen = RectF::new(
        card.x + (card.w - screen_w) * 0.5,
        card.y + pad + (avail_h - screen_h) * 0.5,
        screen_w,
        screen_h,
    );

    let bezel_bg = if palette.is_dark {
        Rgb::new(18, 19, 22)
    } else {
        Rgb::new(26, 28, 32)
    };
    canvas.fill_rounded_rect(screen, 6.0, bezel_bg.d2d());
    canvas.stroke_rounded_rect(screen, 6.0, 1.0, palette.border_strong.d2d());

    let drew_png = summary
        .preview_png
        .as_deref()
        .is_some_and(|p| canvas.draw_cached_png(p, screen.inset(2.0, 2.0)));

    if !drew_png {
        draw_mac_emblem(
            canvas,
            palette,
            screen.x + screen.w * 0.5,
            screen.y + screen.h * 0.44,
        );
        canvas.draw_text(
            "Display Off",
            RectF::new(
                screen.x + 12.0,
                screen.y + screen.h * 0.66,
                screen.w - 24.0,
                18.0,
            ),
            TextStyle::Caption,
            TextAlign::Center,
            true,
            Rgb::new(146, 150, 158).d2d(),
        );
    }

    // Matched full-width action pair beneath preview.
    let power_on_enabled = ctrl.command_state(CommandId::PowerOn).enabled.is_enabled();
    let of_enabled = ctrl
        .command_state(CommandId::BootToOpenFirmware)
        .enabled
        .is_enabled();

    let btn_y = card.bottom() - 44.0;
    let btn_h = 30.0;
    let btn_gap = 8.0;
    let bar_w = (card.w - pad * 2.0).max(160.0);
    let p_w = ((bar_w - btn_gap) * 0.46).clamp(96.0, 136.0);
    let of_w = (bar_w - btn_gap - p_w).max(112.0);
    let start_x = card.x + pad;

    draw_icon_action_button(
        canvas,
        palette,
        pointer,
        RectF::new(start_x, btn_y, p_w, btn_h),
        "\u{E768}",
        "Power On",
        CommandId::PowerOn,
        true,
        power_on_enabled,
        layout,
    );

    if start_x + p_w + btn_gap + of_w <= card.right() - 8.0 {
        draw_icon_action_button(
            canvas,
            palette,
            pointer,
            RectF::new(start_x + p_w + btn_gap, btn_y, of_w, btn_h),
            "\u{E756}",
            "Open Firmware",
            CommandId::BootToOpenFirmware,
            false,
            of_enabled,
            layout,
        );
    }
}

fn render_storage_card(
    canvas: &mut D2dCanvas,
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
    draw_card_header(
        canvas,
        palette,
        x,
        card.y + 11.0,
        w - 84.0,
        "\u{EDA2}",
        "Storage",
    );
    draw_inline_link(
        canvas,
        palette,
        pointer,
        RectF::new(card.right() - 92.0, card.y + 11.0, 76.0, 20.0),
        "Configure...",
        CommandId::OpenVmSettings,
        true,
        "Configure storage drives and disk images",
        layout,
    );
    canvas.draw_line(
        x,
        card.y + 39.0,
        card.right() - 16.0,
        card.y + 39.0,
        1.0,
        palette.border.d2d(),
    );

    if summary.drives.is_empty() {
        canvas.draw_text(
            "No drives attached. Add drives in Settings > Storage.",
            RectF::new(x, card.y + 54.0, w, 20.0),
            TextStyle::Body,
            TextAlign::Left,
            true,
            palette.text_muted.d2d(),
        );
        return;
    }

    let row_h = 36.0;
    let row_gap = 8.0;
    let col_gap = 10.0;
    let two_cols = w >= 520.0;
    let cell_w = if two_cols { (w - col_gap) * 0.5 } else { w };

    for (idx, drive) in summary.drives.iter().enumerate() {
        let row_idx = if two_cols { idx / 2 } else { idx };
        let col_idx = if two_cols { idx % 2 } else { 0 };
        let row_y = card.y + 49.0 + (row_idx as f32) * (row_h + row_gap);
        if row_y + row_h > card.bottom() - 6.0 {
            break;
        }
        let cell_x = x + (col_idx as f32) * (cell_w + col_gap);
        let row_rect = RectF::new(cell_x, row_y, cell_w, row_h);
        canvas.fill_rounded_rect(row_rect, 6.0, palette.bg_control.d2d_alpha(0.65));
        canvas.stroke_rounded_rect(row_rect, 6.0, 1.0, palette.border.d2d());

        let glyph = match drive.kind {
            SummaryDriveKind::Optical => "\u{E958}",
            SummaryDriveKind::Floppy => "\u{E74E}",
            SummaryDriveKind::HardDisk => "\u{EDA2}",
        };
        let icon_color = if drive.has_media {
            palette.text_primary
        } else {
            palette.text_muted
        };
        canvas.draw_text(
            glyph,
            RectF::new(row_rect.x + 10.0, row_rect.y, 18.0, row_rect.h),
            TextStyle::IconSmall,
            TextAlign::Center,
            true,
            icon_color.d2d(),
        );

        let slot_x = row_rect.x + 34.0;
        let slot_w = 78.0;
        canvas.draw_text(
            &drive.slot_label,
            RectF::new(slot_x, row_rect.y, slot_w, row_rect.h),
            TextStyle::Caption,
            TextAlign::Left,
            true,
            palette.text_muted.d2d(),
        );

        // Right-aligned quick action(s) for removable drives (optical and floppy).
        let mut right_edge = row_rect.right() - 10.0;
        if drive.kind != SummaryDriveKind::HardDisk {
            let (eject_tip, insert_tip) = if drive.kind == SummaryDriveKind::Floppy {
                ("Eject floppy disk", "Insert 1.44 MB floppy image")
            } else {
                ("Eject optical disc", "Insert optical disc image")
            };
            if drive.has_media {
                let eject_w = 40.0;
                draw_inline_target_link(
                    canvas,
                    palette,
                    pointer,
                    RectF::new(right_edge - eject_w, row_rect.y, eject_w, row_rect.h),
                    "Eject",
                    HitTarget::EjectMediaSlot(drive.slot_id.clone()),
                    true,
                    eject_tip,
                    layout,
                );
                right_edge -= eject_w + 6.0;
            }
            let ins_w = 50.0;
            draw_inline_target_link(
                canvas,
                palette,
                pointer,
                RectF::new(right_edge - ins_w, row_rect.y, ins_w, row_rect.h),
                "Insert...",
                HitTarget::InsertMediaSlot(drive.slot_id.clone()),
                true,
                insert_tip,
                layout,
            );
            right_edge -= ins_w + 6.0;
        }

        if let Some(detail) = &drive.detail {
            let det_w = 58.0;
            canvas.draw_text(
                detail,
                RectF::new(right_edge - det_w, row_rect.y, det_w, row_rect.h),
                TextStyle::Caption,
                TextAlign::Right,
                true,
                tone_color(palette, drive.tone).d2d(),
            );
            right_edge -= det_w + 6.0;
        }

        let name_x = slot_x + slot_w + 4.0;
        let name_w = (right_edge - name_x).max(36.0);
        canvas.draw_text(
            &drive.media_name,
            RectF::new(name_x, row_rect.y, name_w, row_rect.h),
            if drive.has_media {
                TextStyle::BodyMedium
            } else {
                TextStyle::Body
            },
            TextAlign::Left,
            true,
            if drive.has_media {
                palette.text_primary.d2d()
            } else {
                palette.text_muted.d2d()
            },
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
    draw_card_header(
        canvas,
        palette,
        x,
        card.y + 11.0,
        w - 84.0,
        "\u{E7F1}",
        "Firmware & State",
    );
    draw_inline_link(
        canvas,
        palette,
        pointer,
        RectF::new(card.right() - 92.0, card.y + 11.0, 76.0, 20.0),
        "Snapshots...",
        CommandId::OpenSnapshots,
        true,
        "Open Snapshot Manager",
        layout,
    );
    canvas.draw_line(
        x,
        card.y + 39.0,
        card.right() - 16.0,
        card.y + 39.0,
        1.0,
        palette.border.d2d(),
    );

    // ROM row: status dot + filename + right-aligned soft status pill.
    let rom_y = card.y + 49.0;
    let tone_rgb = tone_color(palette, summary.rom_tone);
    canvas.fill_circle(x + 5.0, rom_y + 11.0, 3.5, tone_rgb.d2d());

    let badge_w = ((summary.rom_status_text.len() as f32) * 6.8 + 18.0).clamp(84.0, 186.0);
    let badge_rect = RectF::new(card.right() - 16.0 - badge_w, rom_y + 1.0, badge_w, 20.0);
    canvas.fill_rounded_rect(badge_rect, 10.0, tone_rgb.d2d_alpha(0.14));
    canvas.draw_text(
        &summary.rom_status_text,
        badge_rect,
        TextStyle::Caption,
        TextAlign::Center,
        true,
        tone_rgb.d2d(),
    );

    let name_w = (badge_rect.x - (x + 16.0) - 10.0).max(60.0);
    canvas.draw_text(
        &summary.rom_display,
        RectF::new(x + 16.0, rom_y, name_w, 22.0),
        TextStyle::BodyMedium,
        TextAlign::Left,
        true,
        palette.text_primary.d2d(),
    );

    // Compact 3-column state footer: NVRAM | PRAM | Snapshots.
    let meta_y = rom_y + 34.0;
    let col_w = w / 3.0;
    let snap_val = if summary.snapshot_count == 1 {
        "1 saved".to_owned()
    } else {
        format!("{} saved", summary.snapshot_count)
    };
    draw_stacked_metric(
        canvas,
        palette,
        x,
        meta_y,
        col_w - 8.0,
        "NVRAM",
        &summary.nvram_summary,
    );
    draw_stacked_metric(
        canvas,
        palette,
        x + col_w,
        meta_y,
        col_w - 8.0,
        "PRAM",
        &summary.pram_summary,
    );
    draw_stacked_metric(
        canvas,
        palette,
        x + col_w * 2.0,
        meta_y,
        col_w,
        "Snapshots",
        &snap_val,
    );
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
    draw_card_header(canvas, palette, x, card.y + 10.0, w, "\u{E70B}", "Notes");
    canvas.draw_text(
        summary.notes.trim(),
        RectF::new(x, card.y + 34.0, w, (card.h - 42.0).max(18.0)),
        TextStyle::BodyWrap,
        TextAlign::Left,
        false,
        palette.text_secondary.d2d(),
    );
}

fn render_hardware_card(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    card: RectF,
    summary: &MachineSummary,
) {
    canvas.fill_rounded_rect(card, 8.0, palette.bg_card.d2d());
    canvas.stroke_rounded_rect(card, 8.0, 1.0, palette.border.d2d());

    let x = card.x + 16.0;
    let w = (card.w - 32.0).max(120.0);
    draw_card_header(canvas, palette, x, card.y + 11.0, w, "\u{E950}", "Hardware");

    canvas.draw_line(
        x,
        card.y + 39.0,
        card.right() - 16.0,
        card.y + 39.0,
        1.0,
        palette.border.d2d(),
    );

    // Clean 2-column × 3-row hardware spec grid (zero internal board slugs).
    let col_gap = 28.0;
    let col_w = ((w - col_gap) * 0.5).max(120.0);
    let col2_x = x + col_w + col_gap;
    let row0 = card.y + 49.0;
    let step = 28.0;

    draw_kv_row(
        canvas,
        palette,
        x,
        row0,
        col_w,
        "Processor",
        &summary.cpu_model,
    );
    draw_kv_row(
        canvas,
        palette,
        x,
        row0 + step,
        col_w,
        "Memory",
        &format!("{} MiB SDRAM", summary.ram_mib),
    );
    draw_kv_row(
        canvas,
        palette,
        x,
        row0 + step * 2.0,
        col_w,
        "Network",
        &summary.network_summary,
    );
    draw_kv_row(
        canvas,
        palette,
        col2_x,
        row0,
        col_w,
        "Display",
        &summary.display_summary,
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
        "MAC Address",
        &summary.mac_address,
    );

    // Neutral Fluent DIMM slot strip along bottom of Hardware card.
    let dimm_y = row0 + step * 3.0 + 6.0;
    if dimm_y + 26.0 <= card.bottom() - 8.0 && summary.dimm_slots > 0 {
        canvas.draw_text(
            "DIMM Slots",
            RectF::new(x, dimm_y, 84.0, 26.0),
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
            .clamp(84.0, 148.0);

        for i in 0..slots {
            let mib = summary.dimm_mib.get(i).copied().unwrap_or(0);
            let s_rect = RectF::new(
                strip_x + (i as f32) * (slot_w + slot_gap),
                dimm_y,
                slot_w,
                26.0,
            );
            if mib > 0 {
                canvas.fill_rounded_rect(s_rect, 5.0, palette.bg_control.d2d());
                canvas.stroke_rounded_rect(s_rect, 5.0, 1.0, palette.border_strong.d2d());
                canvas.fill_circle(
                    s_rect.x + 11.0,
                    s_rect.y + s_rect.h * 0.5,
                    2.5,
                    palette.running.d2d(),
                );
                canvas.draw_text(
                    &format!("Slot {i}"),
                    RectF::new(s_rect.x + 19.0, s_rect.y, 44.0, s_rect.h),
                    TextStyle::Caption,
                    TextAlign::Left,
                    true,
                    palette.text_muted.d2d(),
                );
                canvas.draw_text(
                    &format!("{mib} MiB"),
                    RectF::new(s_rect.x + 60.0, s_rect.y, s_rect.w - 68.0, s_rect.h),
                    TextStyle::BodyMedium,
                    TextAlign::Right,
                    true,
                    palette.text_primary.d2d(),
                );
            } else {
                canvas.fill_rounded_rect(s_rect, 5.0, palette.bg_input.d2d());
                canvas.stroke_rounded_rect(s_rect, 5.0, 1.0, palette.border.d2d());
                canvas.draw_text(
                    &format!("Slot {i} · Empty"),
                    s_rect,
                    TextStyle::Caption,
                    TextAlign::Center,
                    true,
                    palette.text_muted.d2d(),
                );
            }
        }
    }
}

fn draw_card_header(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    x: f32,
    y: f32,
    w: f32,
    icon: &str,
    title: &str,
) {
    canvas.draw_text(
        icon,
        RectF::new(x, y, 18.0, 20.0),
        TextStyle::IconSmall,
        TextAlign::Left,
        true,
        palette.text_secondary.d2d(),
    );
    canvas.draw_text(
        title,
        RectF::new(x + 22.0, y, (w - 22.0).max(40.0), 20.0),
        TextStyle::SectionTitle,
        TextAlign::Left,
        true,
        palette.text_primary.d2d(),
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_inline_link(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    label: &str,
    cmd: CommandId,
    enabled: bool,
    tooltip: &str,
    layout: &mut FrameLayout,
) {
    draw_inline_target_link(
        canvas,
        palette,
        pointer,
        rect,
        label,
        HitTarget::Command(cmd),
        enabled,
        tooltip,
        layout,
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_inline_target_link(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    label: &str,
    target: HitTarget,
    enabled: bool,
    tooltip: &str,
    layout: &mut FrameLayout,
) {
    let hot = enabled && pointer.hovered.as_ref() == Some(&target);
    let color = if !enabled {
        palette.text_muted
    } else if hot {
        palette.accent_hover
    } else {
        palette.accent
    };
    canvas.draw_text(
        label,
        rect,
        TextStyle::Caption,
        TextAlign::Right,
        true,
        color.d2d(),
    );
    layout.hits.push(HitRegion {
        rect,
        target,
        enabled,
        cursor: if enabled {
            CursorKind::Hand
        } else {
            CursorKind::Arrow
        },
        tooltip: Some(tooltip.to_owned()),
    });
}

fn draw_stacked_metric(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    x: f32,
    y: f32,
    w: f32,
    label: &str,
    value: &str,
) {
    canvas.draw_text(
        label,
        RectF::new(x, y, w, 15.0),
        TextStyle::Caption,
        TextAlign::Left,
        true,
        palette.text_muted.d2d(),
    );
    canvas.draw_text(
        value,
        RectF::new(x, y + 16.0, w, 18.0),
        TextStyle::Body,
        TextAlign::Left,
        true,
        palette.text_primary.d2d(),
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_icon_action_button(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    icon: &str,
    label: &str,
    cmd: CommandId,
    primary: bool,
    enabled: bool,
    layout: &mut FrameLayout,
) {
    let target = HitTarget::Command(cmd);
    let hot = enabled && pointer.hovered.as_ref() == Some(&target);
    let down = enabled && pointer.pressed.as_ref() == Some(&target);
    let (bg, border, fg) = button_colors(palette, primary, false, enabled, hot, down);

    canvas.fill_rounded_rect(rect, 5.0, bg.d2d());
    if let Some(b) = border {
        canvas.stroke_rounded_rect(rect, 5.0, 1.0, b.d2d());
    }
    let icon_w = 16.0;
    let label_est = (label.len() as f32) * 6.8;
    let total_w = (icon_w + 6.0 + label_est).min(rect.w - 12.0);
    let sx = rect.x + (rect.w - total_w) * 0.5;
    canvas.draw_text(
        icon,
        RectF::new(sx, rect.y, icon_w, rect.h),
        TextStyle::IconSmall,
        TextAlign::Center,
        true,
        fg.d2d(),
    );
    canvas.draw_text(
        label,
        RectF::new(
            sx + icon_w + 5.0,
            rect.y,
            (rect.right() - (sx + icon_w + 5.0) - 4.0).max(20.0),
            rect.h,
        ),
        TextStyle::BodyMedium,
        TextAlign::Left,
        true,
        fg.d2d(),
    );
    layout.hits.push(HitRegion {
        rect,
        target,
        enabled,
        cursor: if enabled {
            CursorKind::Hand
        } else {
            CursorKind::Arrow
        },
        tooltip: None,
    });
}

fn render_docked_display_workspace(
    canvas: &mut D2dCanvas,
    ctrl: &AppController,
    palette: &WinPalette,
    pointer: &PointerState,
    workspace: RectF,
    disp: &LiveDisplayModel,
    layout: &mut FrameLayout,
) {
    let solved = solve_dock(
        DockRect::new(workspace.x, workspace.y, workspace.w, workspace.h),
        ctrl.dock(),
    );
    let disp_rect = from_dock_rect(solved.display_rect);
    render_live_display(canvas, ctrl, palette, disp_rect, disp, layout);

    for zone in &solved.zones {
        render_dock_zone(canvas, ctrl, palette, pointer, zone, layout);
    }

    if let Some(drag_panel) = pointer.dragging_dock_panel
        && let Some(ref preview) = pointer.dock_drop_preview
    {
        render_dock_drag_overlay(canvas, palette, drag_panel, preview, pointer);
    }

    layout.solved_dock = Some(solved);
}

fn from_dock_rect(r: DockRect) -> RectF {
    RectF::new(r.x, r.y, r.w, r.h)
}

const DOCK_TAB_H: f32 = 28.0;
const DOCK_BAR_H: f32 = 30.0;

const DOCK_TRACE_SUBSYSTEMS: [(TraceSubsystem, &str); 16] = [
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

fn render_dock_zone(
    canvas: &D2dCanvas,
    ctrl: &AppController,
    palette: &WinPalette,
    pointer: &PointerState,
    zone: &SolvedDockZone,
    layout: &mut FrameLayout,
) {
    let zrect = from_dock_rect(zone.rect);
    let srect = from_dock_rect(zone.splitter_rect);

    // 1. Splitter bar separating dock zone from display viewport.
    let split_target = HitTarget::DockSplitter(zone.side);
    let split_hot = pointer.dragging_dock_splitter == Some(zone.side)
        || pointer.hovered.as_ref() == Some(&split_target);
    canvas.fill_rect(srect, palette.bg_sidebar.d2d());
    if split_hot {
        if zone.side.is_horizontal() {
            canvas.fill_rect(
                RectF::new(srect.x + 1.5, srect.y, 2.0, srect.h),
                palette.accent.d2d_alpha(0.85),
            );
        } else {
            canvas.fill_rect(
                RectF::new(srect.x, srect.y + 1.5, srect.w, 2.0),
                palette.accent.d2d_alpha(0.85),
            );
        }
    } else if zone.side.is_horizontal() {
        let lx = srect.x + srect.w * 0.5;
        canvas.draw_line(lx, srect.y, lx, srect.bottom(), 1.0, palette.border.d2d());
    } else {
        let ly = srect.y + srect.h * 0.5;
        canvas.draw_line(srect.x, ly, srect.right(), ly, 1.0, palette.border.d2d());
    }
    layout.hits.push(HitRegion {
        rect: srect,
        target: split_target,
        enabled: true,
        cursor: if zone.side.is_horizontal() {
            CursorKind::SizeWE
        } else {
            CursorKind::SizeNS
        },
        tooltip: None,
    });

    // 2. Zone surface background (terminal input surface).
    canvas.fill_rect(zrect, palette.bg_input.d2d());

    // 3. Fluent Tab Bar.
    let tab_bar = RectF::new(zrect.x, zrect.y, zrect.w, DOCK_TAB_H);
    canvas.fill_rect(tab_bar, palette.bg_sidebar.d2d());
    canvas.draw_line(
        tab_bar.x,
        tab_bar.bottom() - 0.5,
        tab_bar.right(),
        tab_bar.bottom() - 0.5,
        1.0,
        palette.border.d2d(),
    );

    // Right-aligned Pop-Out (Float) and Close icon buttons.
    let icon_sz = 22.0;
    let icon_y = tab_bar.y + (tab_bar.h - icon_sz) * 0.5;
    let close_rect = RectF::new(tab_bar.right() - icon_sz - 4.0, icon_y, icon_sz, icon_sz);
    let pop_rect = RectF::new(close_rect.x - icon_sz - 2.0, icon_y, icon_sz, icon_sz);

    draw_dock_icon_btn(
        canvas,
        palette,
        pointer,
        pop_rect,
        "\u{E8A7}",
        HitTarget::DockPopOut(zone.active_panel),
        "Float in Separate Window",
        layout,
    );
    draw_dock_icon_btn(
        canvas,
        palette,
        pointer,
        close_rect,
        "\u{E8BB}",
        HitTarget::DockClose(zone.active_panel),
        "Close Panel",
        layout,
    );

    // Tabs on the left of tab bar.
    let tabs_right_limit = (pop_rect.x - 6.0).max(tab_bar.x + 40.0);
    let mut tx = tab_bar.x + 6.0;
    for &panel in &zone.panels {
        let is_active = panel == zone.active_panel;
        let label = panel.title();
        let tw = (canvas.measure_text_width(label, TextStyle::Caption) + 22.0)
            .clamp(74.0, 140.0)
            .min((tabs_right_limit - tx).max(0.0));
        if tw < 32.0 {
            break;
        }
        let trect = RectF::new(tx, tab_bar.y + 3.0, tw, DOCK_TAB_H - 3.0);
        let target = HitTarget::DockTab {
            side: zone.side,
            panel,
        };
        let hot = pointer.hovered.as_ref() == Some(&target);
        if is_active {
            canvas.fill_rounded_rect(trect, 4.0, palette.bg_card.d2d());
            canvas.fill_rect(
                RectF::new(trect.x + 4.0, trect.bottom() - 2.0, trect.w - 8.0, 2.0),
                palette.accent.d2d(),
            );
        } else if hot {
            canvas.fill_rounded_rect(trect, 4.0, palette.bg_hover.d2d());
        }
        canvas.draw_text(
            label,
            trect,
            TextStyle::Caption,
            TextAlign::Center,
            true,
            if is_active {
                palette.text_primary.d2d()
            } else {
                palette.text_secondary.d2d()
            },
        );
        layout.hits.push(HitRegion {
            rect: trect,
            target,
            enabled: true,
            cursor: CursorKind::Hand,
            tooltip: Some(format!(
                "{label} — Drag tab to dock on any side or float (Right-click for options)"
            )),
        });
        tx += tw + 4.0;
    }

    // 4. Active Panel Toolbar + Body Rect for native Win32 EDIT.
    let body_top = match zone.active_panel {
        DockPanelId::SerialConsole => {
            render_dock_serial_toolbar(canvas, ctrl, palette, pointer, zrect, layout)
        }
        DockPanelId::DebugTrace => {
            render_dock_trace_toolbar(canvas, ctrl, palette, pointer, zrect, layout)
        }
    };

    let pad = 6.0;
    let body_w = (zrect.w - pad * 2.0).max(0.0);
    let body_h = (zrect.bottom() - body_top - pad * 2.0).max(0.0);
    if body_w >= 24.0 && body_h >= 24.0 {
        let edit_rect = RectF::new(zrect.x + pad, body_top + pad, body_w, body_h);
        match zone.active_panel {
            DockPanelId::SerialConsole => layout.docked_serial_edit_rect = Some(edit_rect),
            DockPanelId::DebugTrace => layout.docked_trace_edit_rect = Some(edit_rect),
        }
    }
}

fn render_dock_serial_toolbar(
    canvas: &D2dCanvas,
    ctrl: &AppController,
    palette: &WinPalette,
    pointer: &PointerState,
    zrect: RectF,
    layout: &mut FrameLayout,
) -> f32 {
    let bar = RectF::new(zrect.x, zrect.y + DOCK_TAB_H, zrect.w, DOCK_BAR_H);
    canvas.fill_rect(bar, palette.bg_canvas.d2d());
    canvas.draw_line(
        bar.x,
        bar.bottom() - 0.5,
        bar.right(),
        bar.bottom() - 0.5,
        1.0,
        palette.border.d2d(),
    );

    let (status_text, connected, can_send, has_text) = match ctrl.selected_profile() {
        Some(p) => match p.devices.serial_a.backend {
            SerialBackendKind::Console => {
                if let Some(live) = ctrl.selected_live()
                    && live.serial_console.is_some()
                {
                    (
                        "SCC A · Connected".to_owned(),
                        true,
                        true,
                        !live.serial_text_cache.is_empty(),
                    )
                } else {
                    ("SCC A · Powered Off".to_owned(), false, false, false)
                }
            }
            SerialBackendKind::Tcp => (
                format!("SCC A · TCP :{}", p.devices.serial_a.tcp_port),
                false,
                false,
                false,
            ),
            SerialBackendKind::File => ("SCC A · File Log".to_owned(), false, false, false),
            SerialBackendKind::None => ("SCC A · Disabled".to_owned(), false, false, false),
        },
        None => ("No Machine".to_owned(), false, false, false),
    };

    let dot_col = if connected {
        palette.running
    } else {
        palette.stopped
    };
    canvas.fill_circle(bar.x + 12.0, bar.y + bar.h * 0.5, 3.5, dot_col.d2d());

    let btn_h = 22.0;
    let btn_y = bar.y + (bar.h - btn_h) * 0.5;
    let clear_r = RectF::new(bar.right() - 56.0, btn_y, 50.0, btn_h);
    let copy_r = RectF::new(clear_r.x - 54.0, btn_y, 48.0, btn_h);

    let status_w = (copy_r.x - (bar.x + 22.0) - 6.0).max(20.0);
    canvas.draw_text(
        &status_text,
        RectF::new(bar.x + 22.0, bar.y, status_w, bar.h),
        TextStyle::Caption,
        TextAlign::Left,
        true,
        palette.text_secondary.d2d(),
    );

    draw_dock_pill_btn(
        canvas,
        palette,
        pointer,
        copy_r,
        "Copy",
        HitTarget::DockSerialCopy,
        has_text,
        false,
        None,
        layout,
    );
    draw_dock_pill_btn(
        canvas,
        palette,
        pointer,
        clear_r,
        "Clear",
        HitTarget::DockSerialClear,
        can_send && has_text,
        false,
        None,
        layout,
    );

    bar.bottom()
}

fn render_dock_trace_toolbar(
    canvas: &D2dCanvas,
    ctrl: &AppController,
    palette: &WinPalette,
    pointer: &PointerState,
    zrect: RectF,
    layout: &mut FrameLayout,
) -> f32 {
    let live = ctrl.selected_live();
    let is_live = live.is_some();
    let paused = live.is_some_and(|v| v.trace_paused);
    let filter = ctrl.selected_trace_filter();

    // Row 1: Action bar (Live/Paused + Clear + Export + Copy | Level + All + None).
    let bar = RectF::new(zrect.x, zrect.y + DOCK_TAB_H, zrect.w, DOCK_BAR_H);
    canvas.fill_rect(bar, palette.bg_canvas.d2d());
    canvas.draw_line(
        bar.x,
        bar.bottom() - 0.5,
        bar.right(),
        bar.bottom() - 0.5,
        1.0,
        palette.border.d2d(),
    );

    let btn_h = 22.0;
    let btn_y = bar.y + (bar.h - btn_h) * 0.5;
    let mut x = bar.x + 8.0;

    // Live / Paused streaming toggle pill with colored status dot.
    let live_w = 66.0;
    let live_r = RectF::new(x, btn_y, live_w, btn_h);
    let live_label = if paused { "Paused" } else { "Live" };
    let live_dot = if !is_live {
        Some(palette.stopped)
    } else if paused {
        Some(palette.paused)
    } else {
        Some(palette.running)
    };
    draw_dock_pill_btn(
        canvas,
        palette,
        pointer,
        live_r,
        live_label,
        HitTarget::DockTraceTogglePause,
        is_live,
        false,
        live_dot,
        layout,
    );
    x += live_w + 5.0;

    let level_label = match filter.max_level {
        TraceLevel::Error => "Error",
        TraceLevel::Warn => "Warn",
        TraceLevel::Info => "Info",
        TraceLevel::Debug => "Debug",
        TraceLevel::Trace => "Trace",
    };
    let lvl_text = format!("{level_label} \u{25BE}");
    let lvl_w = 64.0;
    if x + lvl_w < bar.right() - 6.0 {
        draw_dock_pill_btn(
            canvas,
            palette,
            pointer,
            RectF::new(x, btn_y, lvl_w, btn_h),
            &lvl_text,
            HitTarget::DockTraceLevel,
            is_live,
            false,
            None,
            layout,
        );
        x += lvl_w + 5.0;
    }

    for (label, w, target) in [
        ("Clear", 48.0, HitTarget::DockTraceClear),
        ("Export", 54.0, HitTarget::DockTraceExport),
        ("Copy", 46.0, HitTarget::DockTraceCopy),
    ] {
        if x + w > bar.right() - 88.0 {
            break;
        }
        draw_dock_pill_btn(
            canvas,
            palette,
            pointer,
            RectF::new(x, btn_y, w, btn_h),
            label,
            target,
            is_live,
            false,
            None,
            layout,
        );
        x += w + 5.0;
    }

    // Right-aligned All / None quick toggles.
    let none_r = RectF::new(bar.right() - 48.0, btn_y, 42.0, btn_h);
    let all_r = RectF::new(none_r.x - 38.0, btn_y, 34.0, btn_h);
    if all_r.x > x {
        draw_dock_pill_btn(
            canvas,
            palette,
            pointer,
            all_r,
            "All",
            HitTarget::DockTraceAll,
            is_live,
            false,
            None,
            layout,
        );
        draw_dock_pill_btn(
            canvas,
            palette,
            pointer,
            none_r,
            "None",
            HitTarget::DockTraceNone,
            is_live,
            false,
            None,
            layout,
        );
    }

    // Row 2+: Responsive 16-subsystem toggle pill strip (1 row if wide, 2 or 4 rows if narrow).
    let cols = if zrect.w >= 860.0 {
        16usize
    } else if zrect.w >= 460.0 {
        8usize
    } else {
        4usize
    };
    let rows = 16usize.div_ceil(cols);
    let pill_h = 19.0;
    let gap = 4.0;
    let strip_h = 8.0 + (rows as f32) * pill_h + ((rows.saturating_sub(1)) as f32) * gap;
    let strip = RectF::new(zrect.x, bar.bottom(), zrect.w, strip_h);
    canvas.fill_rect(strip, palette.bg_sidebar.d2d());
    canvas.draw_line(
        strip.x,
        strip.bottom() - 0.5,
        strip.right(),
        strip.bottom() - 0.5,
        1.0,
        palette.border.d2d(),
    );

    let pad_x = 8.0;
    let pill_w = ((zrect.w - pad_x * 2.0 - gap * ((cols - 1) as f32)) / (cols as f32)).max(36.0);
    for (idx, (sub, name)) in DOCK_TRACE_SUBSYSTEMS.iter().enumerate() {
        let r = idx / cols;
        let c = idx % cols;
        let px = zrect.x + pad_x + (c as f32) * (pill_w + gap);
        let py = strip.y + 4.0 + (r as f32) * (pill_h + gap);
        let active = filter.subsystems.contains(*sub);
        draw_dock_pill_btn(
            canvas,
            palette,
            pointer,
            RectF::new(px, py, pill_w, pill_h),
            name,
            HitTarget::DockTraceSub(*sub),
            is_live,
            active,
            None,
            layout,
        );
    }

    strip.bottom()
}

#[allow(clippy::too_many_arguments)]
fn draw_dock_icon_btn(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    glyph: &str,
    target: HitTarget,
    tooltip: &str,
    layout: &mut FrameLayout,
) {
    let hot = pointer.hovered.as_ref() == Some(&target);
    let down = pointer.pressed.as_ref() == Some(&target);
    if down {
        canvas.fill_rounded_rect(rect, 3.0, palette.bg_pressed.d2d());
    } else if hot {
        canvas.fill_rounded_rect(rect, 3.0, palette.bg_hover.d2d());
    }
    canvas.draw_text(
        glyph,
        rect,
        TextStyle::IconSmall,
        TextAlign::Center,
        true,
        if hot {
            palette.text_primary.d2d()
        } else {
            palette.text_secondary.d2d()
        },
    );
    layout.hits.push(HitRegion {
        rect,
        target,
        enabled: true,
        cursor: CursorKind::Hand,
        tooltip: Some(tooltip.to_owned()),
    });
}

#[allow(clippy::too_many_arguments)]
fn draw_dock_pill_btn(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    pointer: &PointerState,
    rect: RectF,
    label: &str,
    target: HitTarget,
    enabled: bool,
    active: bool,
    dot: Option<Rgb>,
    layout: &mut FrameLayout,
) {
    let hot = enabled && pointer.hovered.as_ref() == Some(&target);
    let down = enabled && pointer.pressed.as_ref() == Some(&target);
    let (fill, text_col, border_col) = if !enabled {
        (palette.bg_control, palette.text_muted, Some(palette.border))
    } else if active {
        let f = if down {
            palette.accent_pressed
        } else if hot {
            palette.accent_hover
        } else {
            palette.accent
        };
        (f, palette.accent_text, None)
    } else {
        let f = if down {
            palette.bg_pressed
        } else if hot {
            palette.bg_hover
        } else {
            palette.bg_card
        };
        (f, palette.text_primary, Some(palette.border))
    };

    canvas.fill_rounded_rect(rect, 3.5, fill.d2d());
    if let Some(bc) = border_col {
        canvas.stroke_rounded_rect(rect, 3.5, 1.0, bc.d2d());
    }
    if let Some(dcol) = dot {
        canvas.fill_circle(rect.x + 10.0, rect.y + rect.h * 0.5, 3.2, dcol.d2d());
        canvas.draw_text(
            label,
            RectF::new(rect.x + 16.0, rect.y, (rect.w - 18.0).max(12.0), rect.h),
            TextStyle::Caption,
            TextAlign::Center,
            true,
            text_col.d2d(),
        );
    } else {
        canvas.draw_text(
            label,
            rect,
            TextStyle::Caption,
            TextAlign::Center,
            true,
            text_col.d2d(),
        );
    }
    layout.hits.push(HitRegion {
        rect,
        target,
        enabled,
        cursor: if enabled {
            CursorKind::Hand
        } else {
            CursorKind::Arrow
        },
        tooltip: None,
    });
}

fn render_dock_drag_overlay(
    canvas: &D2dCanvas,
    palette: &WinPalette,
    drag_panel: DockPanelId,
    preview: &DockDropPreview,
    pointer: &PointerState,
) {
    // 1. Translucent preview ghost over target dock region or tab-merge zone.
    if let Some(pr) = preview.preview_rect {
        let r = from_dock_rect(pr).inset(3.0, 3.0);
        canvas.fill_rounded_rect(r, 6.0, palette.accent.d2d_alpha(0.22));
        canvas.stroke_rounded_rect(r, 6.0, 2.0, palette.accent.d2d_alpha(0.90));
    }

    // 2. 4-way Fluent compass drop guide badges centered over the display viewport.
    for g in &preview.guides {
        let r = from_dock_rect(g.rect);
        let is_hot = preview.target == DockDropTarget::DockSide(g.side);
        let fill = if is_hot {
            palette.accent.d2d_alpha(0.92)
        } else {
            palette.bg_card.d2d_alpha(0.88)
        };
        let border = if is_hot {
            palette.accent.d2d()
        } else {
            palette.border_strong.d2d()
        };
        let fg = if is_hot {
            palette.accent_text.d2d()
        } else {
            palette.text_primary.d2d()
        };
        canvas.fill_rounded_rect(r, 6.0, fill);
        canvas.stroke_rounded_rect(r, 6.0, 1.2, border);
        let glyph = match g.side {
            DockSide::Left => "\u{E76B}",
            DockSide::Right => "\u{E76C}",
            DockSide::Top => "\u{E70E}",
            DockSide::Bottom => "\u{E70D}",
        };
        canvas.draw_text(glyph, r, TextStyle::IconSmall, TextAlign::Center, true, fg);
    }

    // 3. Floating drag label pill following cursor.
    let hint = match preview.target {
        DockDropTarget::DockSide(side) => {
            format!("{} -> Dock {}", drag_panel.title(), side.label())
        }
        DockDropTarget::TabMerge(side) => {
            format!("{} -> Tab ({})", drag_panel.title(), side.label())
        }
        DockDropTarget::Float => format!("{} -> Float Window", drag_panel.title()),
    };
    let pill_w = canvas.measure_text_width(&hint, TextStyle::Caption) + 22.0;
    let pill = RectF::new(pointer.mouse_x + 14.0, pointer.mouse_y + 14.0, pill_w, 24.0);
    canvas.fill_rounded_rect(pill, 5.0, palette.bg_card.d2d_alpha(0.95));
    canvas.stroke_rounded_rect(pill, 5.0, 1.2, palette.accent.d2d());
    canvas.draw_text(
        &hint,
        pill,
        TextStyle::Caption,
        TextAlign::Center,
        true,
        palette.text_primary.d2d(),
    );
}

fn render_live_display(
    canvas: &mut D2dCanvas,
    ctrl: &AppController,
    palette: &WinPalette,
    rect: RectF,
    disp: &LiveDisplayModel,
    layout: &mut FrameLayout,
) {
    canvas.fill_rect(rect, Rgb::new(10, 10, 12).d2d());
    layout.display_rect = Some(rect);
    layout.hits.push(HitRegion {
        rect,
        target: HitTarget::DisplayArea,
        enabled: true,
        cursor: CursorKind::Arrow,
        tooltip: None,
    });

    let drew = ctrl.selected_viewport().is_some_and(|vp| {
        canvas.draw_guest_frame(&disp.slug, vp, rect, disp.scale_mode, disp.filter_mode)
    });

    if !drew {
        canvas.draw_text(
            "No Display Signal",
            RectF::new(
                rect.x + 24.0,
                rect.y + rect.h * 0.5 - 14.0,
                (rect.w - 48.0).max(40.0),
                28.0,
            ),
            TextStyle::SectionTitle,
            TextAlign::Center,
            true,
            palette.text_muted.d2d(),
        );
    }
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
        let hit_target = led
            .on_click
            .map_or(HitTarget::StatusIndicator(led.label), |cmd| {
                HitTarget::StatusLed {
                    label: led.label,
                    cmd,
                }
            });
        let hot = pointer.hovered.as_ref() == Some(&hit_target);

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

        layout.hits.push(HitRegion {
            rect: led_rect,
            target: hit_target,
            enabled: clickable,
            cursor: CursorKind::Hand,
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
        cursor: if enabled {
            CursorKind::Hand
        } else {
            CursorKind::Arrow
        },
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
        | CommandId::TapPowerKey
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
        CommandId::PowerOff | CommandId::TapPowerKey => "\u{E7E8}", // PowerButton
        CommandId::OpenAppSettings | CommandId::OpenVmSettings => "\u{E713}", // Settings gear
        CommandId::OpenSnapshots => "\u{E81C}",                     // History / Snapshots
        CommandId::SaveSnapshot => "\u{E74E}",                      // Save
        CommandId::Screenshot => "\u{E722}",                        // Camera
        CommandId::DuplicateMachine => "\u{E8C8}",                  // Copy / Clone
        CommandId::DeleteMachine => "\u{E74D}",                     // Delete / Trash
        CommandId::OpenSerialConsole => "\u{E756}",                 // CommandPrompt
        CommandId::OpenDebugTrace => "\u{E9D9}",                    // Diagnostic
        _ => "\u{E712}",                                            // More
    }
}

fn command_tooltip(cmd: CommandId, fallback: &'static str) -> String {
    match cmd {
        CommandId::NewMachine => "New Virtual Machine (Ctrl+N)".to_owned(),
        CommandId::OpenAppSettings => "Settings (Ctrl+,)".to_owned(),
        CommandId::OpenVmSettings => "VM Settings (Ctrl+D)".to_owned(),
        CommandId::OpenSnapshots => "Snapshot Manager".to_owned(),
        CommandId::DuplicateMachine => "Clone Virtual Machine".to_owned(),
        CommandId::DeleteMachine => "Delete Virtual Machine".to_owned(),
        CommandId::Screenshot => "Save Screenshot".to_owned(),
        CommandId::TapPowerKey => "Soft Power Off (ADB Power Key)".to_owned(),
        CommandId::PowerOff => "Hard Power Off".to_owned(),
        _ => fallback.to_owned(),
    }
}

fn toolbar_icon_colors(
    palette: &WinPalette,
    primary: bool,
    destructive: bool,
    enabled: bool,
    checked: bool,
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
    if checked {
        let bg = if down {
            palette.bg_pressed
        } else if hot {
            palette.bg_hover
        } else {
            palette.bg_selected
        };
        return (Some(bg), Some(palette.accent), palette.accent);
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
