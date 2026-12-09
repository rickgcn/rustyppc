//! Platform-agnostic 4-way Dock layout model, geometry solver, and drag-and-drop hit tester.
//!
//! Tool panels ([`DockPanelId`]) can be docked on any of the four sides (`Left`, `Right`, `Top`,
//! `Bottom`) around the central guest display backdrop, merged as tabs within the same dock zone,
//! resized via draggable splitters, or popped out into independent floating OS windows. All state
//! serializes cleanly into `library.toml` via [`crate::core::store::LibraryPrefs`].

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::core::store::WindowGeometry;

/// Width/height in DIPs of the interactive splitter bar separating a dock zone from the display.
pub const SPLITTER_THICKNESS_DIP: f32 = 5.0;
/// Minimum horizontal space in DIPs reserved for the central guest display viewport.
pub const MIN_DISPLAY_WIDTH_DIP: f32 = 240.0;
/// Minimum vertical space in DIPs reserved for the central guest display viewport.
pub const MIN_DISPLAY_HEIGHT_DIP: f32 = 160.0;
/// Maximum size in DIPs a dock zone may store in preferences.
pub const MAX_ZONE_SIZE_DIP: u32 = 1200;
/// Distance outside the workspace rect in DIPs before a dragged tab turns into a floating window.
pub const FLOAT_DRAG_MARGIN_DIP: f32 = 24.0;

/// Dockable tool panel hosted inside the workspace Dock or as a floating OS window.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DockPanelId {
    SerialConsole,
    DebugTrace,
}

impl DockPanelId {
    pub const ALL: [Self; 2] = [Self::SerialConsole, Self::DebugTrace];

    pub const fn title(self) -> &'static str {
        match self {
            Self::SerialConsole => "Serial Console",
            Self::DebugTrace => "Debug Trace",
        }
    }

    pub const fn default_side(self) -> DockSide {
        match self {
            Self::SerialConsole => DockSide::Right,
            Self::DebugTrace => DockSide::Bottom,
        }
    }
}

/// Edge of the right workspace pane where a dock zone attaches around the central display.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum DockSide {
    Left,
    Right,
    Top,
    Bottom,
}

impl DockSide {
    pub const ALL: [Self; 4] = [Self::Left, Self::Right, Self::Top, Self::Bottom];

    pub const fn is_horizontal(self) -> bool {
        matches!(self, Self::Left | Self::Right)
    }

    pub const fn default_size_dip(self) -> u32 {
        match self {
            Self::Left | Self::Right => 360,
            Self::Top | Self::Bottom => 230,
        }
    }

    pub const fn min_size_dip(self) -> u32 {
        match self {
            Self::Left | Self::Right => 220,
            Self::Top | Self::Bottom => 150,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Left => "Left",
            Self::Right => "Right",
            Self::Top => "Top",
            Self::Bottom => "Bottom",
        }
    }
}

/// Persisted state for one of the four dock zones (`Left`, `Right`, `Top`, `Bottom`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct DockZoneState {
    pub panels: Vec<DockPanelId>,
    pub active_tab: usize,
    pub size_dip: u32,
}

impl Default for DockZoneState {
    fn default() -> Self {
        Self {
            panels: Vec::new(),
            active_tab: 0,
            size_dip: 300,
        }
    }
}

impl DockZoneState {
    fn for_side(side: DockSide) -> Self {
        Self {
            panels: Vec::new(),
            active_tab: 0,
            size_dip: side.default_size_dip(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.panels.is_empty()
    }

    pub fn active_panel(&self) -> Option<DockPanelId> {
        if self.panels.is_empty() {
            return None;
        }
        let idx = self.active_tab.min(self.panels.len() - 1);
        Some(self.panels[idx])
    }

    fn normalize(&mut self, side: DockSide) {
        let mut seen = Vec::with_capacity(self.panels.len());
        for &p in &self.panels {
            if !seen.contains(&p) {
                seen.push(p);
            }
        }
        self.panels = seen;
        if self.panels.is_empty() {
            self.active_tab = 0;
        } else if self.active_tab >= self.panels.len() {
            self.active_tab = self.panels.len() - 1;
        }
        self.size_dip = self.size_dip.clamp(side.min_size_dip(), MAX_ZONE_SIZE_DIP);
    }
}

/// Persisted floating-window entry for a popped-out dock panel.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FloatingPanelState {
    pub panel: DockPanelId,
    pub geometry: Option<WindowGeometry>,
}

/// Drop target resolved while dragging a dock tab across the workspace.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DockDropTarget {
    /// Dock onto one of the four outer/inner edges of the display workspace.
    DockSide(DockSide),
    /// Merge as a tab inside an already-open dock zone on `DockSide`.
    TabMerge(DockSide),
    /// Detach into an independent floating OS window.
    Float,
}

/// Complete serializable Dock layout persisted inside `library.toml`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct DockLayoutState {
    pub left: DockZoneState,
    pub right: DockZoneState,
    pub top: DockZoneState,
    pub bottom: DockZoneState,
    pub floating: Vec<FloatingPanelState>,
    pub last_side: BTreeMap<DockPanelId, DockSide>,
    pub floating_geometries: BTreeMap<DockPanelId, WindowGeometry>,
}

impl Default for DockLayoutState {
    fn default() -> Self {
        Self {
            left: DockZoneState::for_side(DockSide::Left),
            right: DockZoneState::for_side(DockSide::Right),
            top: DockZoneState::for_side(DockSide::Top),
            bottom: DockZoneState::for_side(DockSide::Bottom),
            floating: Vec::new(),
            last_side: BTreeMap::new(),
            floating_geometries: BTreeMap::new(),
        }
    }
}

impl DockLayoutState {
    pub fn zone(&self, side: DockSide) -> &DockZoneState {
        match side {
            DockSide::Left => &self.left,
            DockSide::Right => &self.right,
            DockSide::Top => &self.top,
            DockSide::Bottom => &self.bottom,
        }
    }

    pub fn zone_mut(&mut self, side: DockSide) -> &mut DockZoneState {
        match side {
            DockSide::Left => &mut self.left,
            DockSide::Right => &mut self.right,
            DockSide::Top => &mut self.top,
            DockSide::Bottom => &mut self.bottom,
        }
    }

    /// Removes duplicate panel occurrences across zones/floating and clamps sizes & active tabs.
    pub fn normalize(&mut self) {
        let mut claimed = Vec::new();
        for side in DockSide::ALL {
            let z = self.zone_mut(side);
            z.panels.retain(|p| {
                if claimed.contains(p) {
                    false
                } else {
                    claimed.push(*p);
                    true
                }
            });
            z.normalize(side);
        }
        self.floating.retain(|f| {
            if claimed.contains(&f.panel) {
                false
            } else {
                claimed.push(f.panel);
                true
            }
        });
    }

    pub fn find_docked(&self, panel: DockPanelId) -> Option<(DockSide, usize)> {
        for side in DockSide::ALL {
            if let Some(idx) = self.zone(side).panels.iter().position(|&p| p == panel) {
                return Some((side, idx));
            }
        }
        None
    }

    pub fn is_docked(&self, panel: DockPanelId) -> bool {
        self.find_docked(panel).is_some()
    }

    pub fn is_active_docked(&self, panel: DockPanelId) -> bool {
        self.find_docked(panel)
            .is_some_and(|(side, _)| self.zone(side).active_panel() == Some(panel))
    }

    pub fn is_floating(&self, panel: DockPanelId) -> bool {
        self.floating.iter().any(|f| f.panel == panel)
    }

    pub fn is_open(&self, panel: DockPanelId) -> bool {
        self.is_docked(panel) || self.is_floating(panel)
    }

    pub fn floating_geometry(&self, panel: DockPanelId) -> Option<WindowGeometry> {
        self.floating
            .iter()
            .find(|f| f.panel == panel)
            .and_then(|f| f.geometry)
            .or_else(|| self.floating_geometries.get(&panel).copied())
    }

    /// Opens `panel` (or focuses its tab if docked) and returns `true` when it is floating.
    pub fn open_panel(&mut self, panel: DockPanelId) -> bool {
        if self.is_floating(panel) {
            return true;
        }
        if let Some((side, idx)) = self.find_docked(panel) {
            self.zone_mut(side).active_tab = idx;
            return false;
        }
        let side = self
            .last_side
            .get(&panel)
            .copied()
            .unwrap_or_else(|| panel.default_side());
        let z = self.zone_mut(side);
        z.panels.push(panel);
        z.active_tab = z.panels.len() - 1;
        self.last_side.insert(panel, side);
        false
    }

    /// Toggles `panel`: opens if closed, activates its tab if buried behind another tab, or closes
    /// it if already visible. Returns `(is_now_open, is_now_floating)`.
    pub fn toggle_panel(&mut self, panel: DockPanelId) -> (bool, bool) {
        if self.is_floating(panel) {
            self.close_panel(panel);
            return (false, false);
        }
        if let Some((side, idx)) = self.find_docked(panel) {
            if self.zone(side).active_tab == idx {
                self.close_panel(panel);
                return (false, false);
            }
            self.zone_mut(side).active_tab = idx;
            return (true, false);
        }
        let floating = self.open_panel(panel);
        (true, floating)
    }

    /// Closes `panel` from whichever dock zone or floating window currently hosts it.
    pub fn close_panel(&mut self, panel: DockPanelId) {
        if let Some((side, _)) = self.find_docked(panel) {
            self.last_side.insert(panel, side);
            let z = self.zone_mut(side);
            z.panels.retain(|&p| p != panel);
            z.normalize(side);
        }
        if let Some(pos) = self.floating.iter().position(|f| f.panel == panel) {
            if let Some(geom) = self.floating[pos].geometry {
                self.floating_geometries.insert(panel, geom);
            }
            self.floating.remove(pos);
        }
    }

    pub fn select_tab(&mut self, side: DockSide, panel: DockPanelId) {
        let z = self.zone_mut(side);
        if let Some(idx) = z.panels.iter().position(|&p| p == panel) {
            z.active_tab = idx;
        }
    }

    /// Moves `panel` to `target` (`Left`/`Right`/`Top`/`Bottom`, tab-merge, or floating window).
    pub fn move_panel(&mut self, panel: DockPanelId, target: DockDropTarget) {
        let prev_geom = self.floating_geometry(panel);
        self.remove_without_forgetting(panel);
        match target {
            DockDropTarget::DockSide(side) | DockDropTarget::TabMerge(side) => {
                let z = self.zone_mut(side);
                z.panels.push(panel);
                z.active_tab = z.panels.len() - 1;
                z.normalize(side);
                self.last_side.insert(panel, side);
            }
            DockDropTarget::Float => {
                self.floating.push(FloatingPanelState {
                    panel,
                    geometry: prev_geom,
                });
            }
        }
    }

    /// Re-attaches a floating panel back into `side` (or its remembered previous dock side).
    pub fn dock_floating_panel(&mut self, panel: DockPanelId, side: Option<DockSide>) {
        let target_side = side
            .or_else(|| self.last_side.get(&panel).copied())
            .unwrap_or_else(|| panel.default_side());
        self.move_panel(panel, DockDropTarget::DockSide(target_side));
    }

    pub fn resize_side(&mut self, side: DockSide, size_dip: u32) {
        let z = self.zone_mut(side);
        z.size_dip = size_dip.clamp(side.min_size_dip(), MAX_ZONE_SIZE_DIP);
    }

    pub fn set_floating_geometry(&mut self, panel: DockPanelId, geom: WindowGeometry) {
        self.floating_geometries.insert(panel, geom);
        if let Some(entry) = self.floating.iter_mut().find(|f| f.panel == panel) {
            entry.geometry = Some(geom);
        }
    }

    fn remove_without_forgetting(&mut self, panel: DockPanelId) {
        for side in DockSide::ALL {
            let z = self.zone_mut(side);
            if z.panels.contains(&panel) {
                z.panels.retain(|&p| p != panel);
                z.normalize(side);
            }
        }
        if let Some(pos) = self.floating.iter().position(|f| f.panel == panel) {
            if let Some(geom) = self.floating[pos].geometry {
                self.floating_geometries.insert(panel, geom);
            }
            self.floating.remove(pos);
        }
    }
}

/// Platform-agnostic rectangle in DIP coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DockRect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl DockRect {
    pub const fn new(x: f32, y: f32, w: f32, h: f32) -> Self {
        Self { x, y, w, h }
    }

    pub fn right(self) -> f32 {
        self.x + self.w
    }

    pub fn bottom(self) -> f32 {
        self.y + self.h
    }

    pub fn contains(self, px: f32, py: f32) -> bool {
        px >= self.x && px < self.right() && py >= self.y && py < self.bottom()
    }
}

/// Geometry solved for one active (non-empty) dock zone.
#[derive(Debug, Clone, PartialEq)]
pub struct SolvedDockZone {
    pub side: DockSide,
    pub rect: DockRect,
    pub splitter_rect: DockRect,
    pub panels: Vec<DockPanelId>,
    pub active_panel: DockPanelId,
}

/// Complete solved geometry of the right workspace pane with central display and active dock zones.
#[derive(Debug, Clone, PartialEq)]
pub struct SolvedDock {
    pub workspace: DockRect,
    pub display_rect: DockRect,
    pub zones: Vec<SolvedDockZone>,
}

impl SolvedDock {
    pub fn zone(&self, side: DockSide) -> Option<&SolvedDockZone> {
        self.zones.iter().find(|z| z.side == side)
    }

    pub fn splitter_at(&self, px: f32, py: f32) -> Option<DockSide> {
        self.zones
            .iter()
            .find(|z| z.splitter_rect.contains(px, py))
            .map(|z| z.side)
    }
}

/// Visual drop guide button rendered while dragging a dock tab.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DockGuideBadge {
    pub side: DockSide,
    pub rect: DockRect,
}

/// Live hit-test result while dragging a dock tab across the workspace.
#[derive(Debug, Clone, PartialEq)]
pub struct DockDropPreview {
    pub target: DockDropTarget,
    pub preview_rect: Option<DockRect>,
    pub guides: [DockGuideBadge; 4],
}

/// Solves exact DIP rectangles for the central guest display and every non-empty dock zone.
///
/// `Left` and `Right` dock zones claim full workspace height first; `Top` and `Bottom` zones then
/// occupy the remaining central width above and below the guest display viewport.
pub fn solve_dock(workspace: DockRect, layout: &DockLayoutState) -> SolvedDock {
    let mut cx = workspace.x;
    let mut cy = workspace.y;
    let mut cw = workspace.w.max(0.0);
    let mut ch = workspace.h.max(0.0);
    let mut zones = Vec::with_capacity(4);

    let has_left = !layout.left.is_empty();
    let has_right = !layout.right.is_empty();
    let split = SPLITTER_THICKNESS_DIP;

    // 1. Horizontal budget for Left + Right while protecting MIN_DISPLAY_WIDTH_DIP.
    let horiz_splitters = (u8::from(has_left) + u8::from(has_right)) as f32 * split;
    let avail_h = (cw - MIN_DISPLAY_WIDTH_DIP - horiz_splitters).max(0.0);
    let mut left_w = if has_left {
        (layout.left.size_dip as f32).max(DockSide::Left.min_size_dip() as f32)
    } else {
        0.0
    };
    let mut right_w = if has_right {
        (layout.right.size_dip as f32).max(DockSide::Right.min_size_dip() as f32)
    } else {
        0.0
    };
    if left_w + right_w > avail_h && (left_w + right_w) > 0.0 {
        let scale = avail_h / (left_w + right_w);
        left_w = (left_w * scale).floor();
        right_w = (right_w * scale).floor();
    }

    if has_left && left_w >= 80.0 {
        let rect = DockRect::new(cx, cy, left_w, ch);
        let splitter_rect = DockRect::new(cx + left_w, cy, split, ch);
        if let Some(active_panel) = layout.left.active_panel() {
            zones.push(SolvedDockZone {
                side: DockSide::Left,
                rect,
                splitter_rect,
                panels: layout.left.panels.clone(),
                active_panel,
            });
            cx += left_w + split;
            cw = (cw - left_w - split).max(0.0);
        }
    }

    if has_right && right_w >= 80.0 {
        let rx = cx + cw - right_w;
        let rect = DockRect::new(rx, cy, right_w, ch);
        let splitter_rect = DockRect::new(rx - split, cy, split, ch);
        if let Some(active_panel) = layout.right.active_panel() {
            zones.push(SolvedDockZone {
                side: DockSide::Right,
                rect,
                splitter_rect,
                panels: layout.right.panels.clone(),
                active_panel,
            });
            cw = (cw - right_w - split).max(0.0);
        }
    }

    // 2. Vertical budget for Top + Bottom inside the remaining central column.
    let has_top = !layout.top.is_empty();
    let has_bottom = !layout.bottom.is_empty();
    let vert_splitters = (u8::from(has_top) + u8::from(has_bottom)) as f32 * split;
    let avail_v = (ch - MIN_DISPLAY_HEIGHT_DIP - vert_splitters).max(0.0);
    let mut top_h = if has_top {
        (layout.top.size_dip as f32).max(DockSide::Top.min_size_dip() as f32)
    } else {
        0.0
    };
    let mut bottom_h = if has_bottom {
        (layout.bottom.size_dip as f32).max(DockSide::Bottom.min_size_dip() as f32)
    } else {
        0.0
    };
    if top_h + bottom_h > avail_v && (top_h + bottom_h) > 0.0 {
        let scale = avail_v / (top_h + bottom_h);
        top_h = (top_h * scale).floor();
        bottom_h = (bottom_h * scale).floor();
    }

    if has_top && top_h >= 72.0 {
        let rect = DockRect::new(cx, cy, cw, top_h);
        let splitter_rect = DockRect::new(cx, cy + top_h, cw, split);
        if let Some(active_panel) = layout.top.active_panel() {
            zones.push(SolvedDockZone {
                side: DockSide::Top,
                rect,
                splitter_rect,
                panels: layout.top.panels.clone(),
                active_panel,
            });
            cy += top_h + split;
            ch = (ch - top_h - split).max(0.0);
        }
    }

    if has_bottom && bottom_h >= 72.0 {
        let by = cy + ch - bottom_h;
        let rect = DockRect::new(cx, by, cw, bottom_h);
        let splitter_rect = DockRect::new(cx, by - split, cw, split);
        if let Some(active_panel) = layout.bottom.active_panel() {
            zones.push(SolvedDockZone {
                side: DockSide::Bottom,
                rect,
                splitter_rect,
                panels: layout.bottom.panels.clone(),
                active_panel,
            });
            ch = (ch - bottom_h - split).max(0.0);
        }
    }

    SolvedDock {
        workspace,
        display_rect: DockRect::new(cx, cy, cw, ch),
        zones,
    }
}

/// Computes the 4 compass drop-guide badges and active drop target preview for a dragged tab.
pub fn hit_test_drop_target(
    solved: &SolvedDock,
    drag_panel: DockPanelId,
    px: f32,
    py: f32,
) -> DockDropPreview {
    let ws = solved.workspace;
    let disp = solved.display_rect;
    let badge = 36.0f32;
    let gap = 14.0f32;
    let cx = disp.x + disp.w * 0.5;
    let cy = disp.y + disp.h * 0.5;

    let guides = [
        DockGuideBadge {
            side: DockSide::Left,
            rect: DockRect::new(
                (cx - badge * 1.5 - gap).max(ws.x + 8.0),
                cy - badge * 0.5,
                badge,
                badge,
            ),
        },
        DockGuideBadge {
            side: DockSide::Right,
            rect: DockRect::new(
                (cx + badge * 0.5 + gap).min(ws.right() - badge - 8.0),
                cy - badge * 0.5,
                badge,
                badge,
            ),
        },
        DockGuideBadge {
            side: DockSide::Top,
            rect: DockRect::new(
                cx - badge * 0.5,
                (cy - badge * 1.5 - gap).max(ws.y + 8.0),
                badge,
                badge,
            ),
        },
        DockGuideBadge {
            side: DockSide::Bottom,
            rect: DockRect::new(
                cx - badge * 0.5,
                (cy + badge * 0.5 + gap).min(ws.bottom() - badge - 8.0),
                badge,
                badge,
            ),
        },
    ];

    // 1. Outside workspace by margin -> Float into independent OS window.
    if px < ws.x - FLOAT_DRAG_MARGIN_DIP
        || px > ws.right() + FLOAT_DRAG_MARGIN_DIP
        || py < ws.y - FLOAT_DRAG_MARGIN_DIP
        || py > ws.bottom() + FLOAT_DRAG_MARGIN_DIP
    {
        return DockDropPreview {
            target: DockDropTarget::Float,
            preview_rect: None,
            guides,
        };
    }

    // 2. Direct hit on one of the 4 compass guide badges.
    for g in &guides {
        if g.rect.contains(px, py) {
            return DockDropPreview {
                target: DockDropTarget::DockSide(g.side),
                preview_rect: Some(side_preview_rect(ws, disp, g.side)),
                guides,
            };
        }
    }

    // 3. Hovering an existing dock zone that contains at least one other panel -> TabMerge.
    for z in &solved.zones {
        if z.rect.contains(px, py) && z.panels.iter().any(|&p| p != drag_panel) {
            return DockDropPreview {
                target: DockDropTarget::TabMerge(z.side),
                preview_rect: Some(z.rect),
                guides,
            };
        }
    }

    // 4. Nearest workspace edge (normalized distance from center picks Left/Right/Top/Bottom).
    let rel_x = ((px - ws.x) / ws.w.max(1.0) - 0.5) * 2.0;
    let rel_y = ((py - ws.y) / ws.h.max(1.0) - 0.5) * 2.0;
    let side = if rel_x.abs() >= rel_y.abs() {
        if rel_x < 0.0 {
            DockSide::Left
        } else {
            DockSide::Right
        }
    } else if rel_y < 0.0 {
        DockSide::Top
    } else {
        DockSide::Bottom
    };

    DockDropPreview {
        target: DockDropTarget::DockSide(side),
        preview_rect: Some(side_preview_rect(ws, disp, side)),
        guides,
    }
}

fn side_preview_rect(ws: DockRect, disp: DockRect, side: DockSide) -> DockRect {
    match side {
        DockSide::Left => {
            let w = (ws.w * 0.30).clamp(200.0, 380.0).min(ws.w * 0.45);
            DockRect::new(ws.x, ws.y, w, ws.h)
        }
        DockSide::Right => {
            let w = (ws.w * 0.30).clamp(200.0, 380.0).min(ws.w * 0.45);
            DockRect::new(ws.right() - w, ws.y, w, ws.h)
        }
        DockSide::Top => {
            let h = (ws.h * 0.32).clamp(150.0, 260.0).min(ws.h * 0.45);
            DockRect::new(disp.x, ws.y, disp.w.max(ws.w * 0.5), h)
        }
        DockSide::Bottom => {
            let h = (ws.h * 0.32).clamp(150.0, 260.0).min(ws.h * 0.45);
            DockRect::new(disp.x, ws.bottom() - h, disp.w.max(ws.w * 0.5), h)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dock_layout_open_tab_merge_float_and_reattach_roundtrip() {
        let mut dock = DockLayoutState::default();
        assert!(!dock.is_open(DockPanelId::SerialConsole));
        assert!(!dock.is_open(DockPanelId::DebugTrace));

        // Open defaults: SerialConsole -> Right, DebugTrace -> Bottom.
        assert!(!dock.open_panel(DockPanelId::SerialConsole));
        assert!(!dock.open_panel(DockPanelId::DebugTrace));
        assert_eq!(
            dock.find_docked(DockPanelId::SerialConsole),
            Some((DockSide::Right, 0))
        );
        assert_eq!(
            dock.find_docked(DockPanelId::DebugTrace),
            Some((DockSide::Bottom, 0))
        );

        // Merge SerialConsole into Bottom as second tab.
        dock.move_panel(
            DockPanelId::SerialConsole,
            DockDropTarget::TabMerge(DockSide::Bottom),
        );
        assert!(dock.right.is_empty());
        assert_eq!(
            dock.bottom.panels,
            vec![DockPanelId::DebugTrace, DockPanelId::SerialConsole]
        );
        assert_eq!(dock.bottom.active_panel(), Some(DockPanelId::SerialConsole));

        // Pop out DebugTrace into floating window and snap back.
        dock.move_panel(DockPanelId::DebugTrace, DockDropTarget::Float);
        assert!(dock.is_floating(DockPanelId::DebugTrace));
        assert_eq!(dock.bottom.panels, vec![DockPanelId::SerialConsole]);

        dock.dock_floating_panel(DockPanelId::DebugTrace, None);
        assert!(!dock.is_floating(DockPanelId::DebugTrace));
        assert_eq!(
            dock.find_docked(DockPanelId::DebugTrace),
            Some((DockSide::Bottom, 1))
        );

        // Close and reopen restores remembered side.
        dock.close_panel(DockPanelId::SerialConsole);
        assert!(!dock.is_open(DockPanelId::SerialConsole));
        dock.open_panel(DockPanelId::SerialConsole);
        assert_eq!(
            dock.find_docked(DockPanelId::SerialConsole),
            Some((DockSide::Bottom, 1))
        );
    }

    #[test]
    fn solve_dock_protects_minimum_display_and_hit_tests_targets() {
        let mut dock = DockLayoutState::default();
        dock.open_panel(DockPanelId::SerialConsole); // Right (360)
        dock.open_panel(DockPanelId::DebugTrace); // Bottom (230)

        let ws = DockRect::new(260.0, 44.0, 1000.0, 700.0);
        let solved = solve_dock(ws, &dock);
        assert_eq!(solved.zones.len(), 2);
        assert!(solved.display_rect.w >= MIN_DISPLAY_WIDTH_DIP);
        assert!(solved.display_rect.h >= MIN_DISPLAY_HEIGHT_DIP);

        let right = solved.zone(DockSide::Right).unwrap();
        let bottom = solved.zone(DockSide::Bottom).unwrap();
        assert_eq!(right.rect.h, 700.0);
        assert_eq!(bottom.rect.w, solved.display_rect.w);

        // Dragging outside workspace resolves to Float.
        let outside = hit_test_drop_target(&solved, DockPanelId::DebugTrace, 10.0, 400.0);
        assert_eq!(outside.target, DockDropTarget::Float);
        assert!(outside.preview_rect.is_none());

        // Dragging DebugTrace onto Right zone resolves to TabMerge(Right).
        let merge = hit_test_drop_target(
            &solved,
            DockPanelId::DebugTrace,
            right.rect.x + 50.0,
            right.rect.y + 50.0,
        );
        assert_eq!(merge.target, DockDropTarget::TabMerge(DockSide::Right));
    }
}
