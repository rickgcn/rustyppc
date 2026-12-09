//! Shared physical-pixel display geometry calculations for all native shells.

use crate::core::store::{FilterMode, ScaleMode};

/// Integer physical-pixel rectangle inside a display surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RectPx {
    pub x: i32,
    pub y: i32,
    pub width: u32,
    pub height: u32,
}

/// Computes the centered destination rectangle in physical pixels for a guest frame inside `canvas`.
pub fn compute_picture_rect(
    canvas_w: u32,
    canvas_h: u32,
    guest_w: u32,
    guest_h: u32,
    mode: ScaleMode,
) -> RectPx {
    let cw = canvas_w.max(1);
    let ch = canvas_h.max(1);
    let gw = guest_w.max(1);
    let gh = guest_h.max(1);

    let (draw_w, draw_h) = match mode {
        ScaleMode::Fit => fit_preserving_aspect(cw, ch, gw, gh),
        ScaleMode::Actual => {
            if gw <= cw && gh <= ch {
                (gw, gh)
            } else {
                fit_preserving_aspect(cw, ch, gw, gh)
            }
        }
        ScaleMode::Double => {
            let tw = gw.saturating_mul(2);
            let th = gh.saturating_mul(2);
            if tw <= cw && th <= ch {
                (tw, th)
            } else {
                fit_preserving_aspect(cw, ch, gw, gh)
            }
        }
        ScaleMode::Stretch => (cw, ch),
    };

    let x = ((cw.saturating_sub(draw_w)) / 2) as i32;
    let y = ((ch.saturating_sub(draw_h)) / 2) as i32;
    RectPx {
        x,
        y,
        width: draw_w.max(1),
        height: draw_h.max(1),
    }
}

/// Returns `true` when nearest-neighbor sampling should be used (either explicitly requested or
/// at an exact integer pixel multiple).
pub fn should_use_nearest(dest: RectPx, guest_w: u32, guest_h: u32, filter: FilterMode) -> bool {
    if filter == FilterMode::Nearest {
        return true;
    }
    guest_w > 0
        && guest_h > 0
        && dest.width.is_multiple_of(guest_w)
        && dest.height.is_multiple_of(guest_h)
}

fn fit_preserving_aspect(cw: u32, ch: u32, gw: u32, gh: u32) -> (u32, u32) {
    let lhs = u64::from(cw) * u64::from(gh);
    let rhs = u64::from(ch) * u64::from(gw);
    if lhs <= rhs {
        let draw_w = cw;
        let draw_h = ((u64::from(cw) * u64::from(gh)) / u64::from(gw)).max(1) as u32;
        (draw_w, draw_h.min(ch))
    } else {
        let draw_h = ch;
        let draw_w = ((u64::from(ch) * u64::from(gw)) / u64::from(gh)).max(1) as u32;
        (draw_w.min(cw), draw_h)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compute_picture_rect_preserves_aspect_and_integer_multiples() {
        let fit = compute_picture_rect(1280, 720, 640, 480, ScaleMode::Fit);
        assert_eq!(fit.height, 720);
        assert_eq!(fit.width, 960);
        assert_eq!(fit.x, 160);
        assert_eq!(fit.y, 0);

        let actual = compute_picture_rect(1280, 720, 640, 480, ScaleMode::Actual);
        assert_eq!(
            actual,
            RectPx {
                x: 320,
                y: 120,
                width: 640,
                height: 480
            }
        );
        assert!(should_use_nearest(actual, 640, 480, FilterMode::Linear));

        let dbl = compute_picture_rect(1400, 1000, 640, 480, ScaleMode::Double);
        assert_eq!(dbl.width, 1280);
        assert_eq!(dbl.height, 960);
        assert!(should_use_nearest(dbl, 640, 480, FilterMode::Linear));

        let stretch = compute_picture_rect(1280, 720, 640, 480, ScaleMode::Stretch);
        assert_eq!(
            stretch,
            RectPx {
                x: 0,
                y: 0,
                width: 1280,
                height: 720
            }
        );
    }
}
