//! Platform-independent physical key codes and input-capture state machine (`Ctrl+Alt+G` release).
//!
//! Each OS shell maps native hardware scan codes (Win32 `WM_KEYDOWN` scan code, macOS virtual
//! key code, Linux evdev keycode) into [`PhysicalKey`], keeping all Mac keyboard mapping and
//! capture release rules shared in `core`.

use rustyppc_devices::input::{HostInputEvent, HostKey, MouseButton};

/// Layout-independent physical key position on an ANSI/ISO host keyboard.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum PhysicalKey {
    A,
    B,
    C,
    D,
    E,
    F,
    G,
    H,
    I,
    J,
    K,
    L,
    M,
    N,
    O,
    P,
    Q,
    R,
    S,
    T,
    U,
    V,
    W,
    X,
    Y,
    Z,
    Digit0,
    Digit1,
    Digit2,
    Digit3,
    Digit4,
    Digit5,
    Digit6,
    Digit7,
    Digit8,
    Digit9,
    Minus,
    Equal,
    LeftBracket,
    RightBracket,
    Backslash,
    Semicolon,
    Quote,
    Grave,
    Comma,
    Period,
    Slash,
    Enter,
    Tab,
    Space,
    Backspace,
    Escape,
    CapsLock,
    LeftShift,
    RightShift,
    LeftControl,
    RightControl,
    LeftAlt,
    RightAlt,
    LeftSuper,
    RightSuper,
    ArrowLeft,
    ArrowRight,
    ArrowDown,
    ArrowUp,
    F1,
    F2,
    F3,
    F4,
    F5,
    F6,
    F7,
    F8,
    F9,
    F10,
    F11,
    F12,
    PrintScreen,
    ScrollLock,
    Pause,
    Insert,
    Home,
    PageUp,
    Delete,
    End,
    PageDown,
    NumLock,
    Numpad0,
    Numpad1,
    Numpad2,
    Numpad3,
    Numpad4,
    Numpad5,
    Numpad6,
    Numpad7,
    Numpad8,
    Numpad9,
    NumpadDecimal,
    NumpadMultiply,
    NumpadAdd,
    NumpadSubtract,
    NumpadDivide,
    NumpadEnter,
    NumpadEqual,
}

/// Maps a physical host key to the corresponding Macintosh [`HostKey`].
///
/// Maps PC `Alt` to Mac `Option` and PC `Win`/`Super` to Mac `Command`.
pub fn map_physical_key(key: PhysicalKey) -> HostKey {
    match key {
        PhysicalKey::A => HostKey::A,
        PhysicalKey::B => HostKey::B,
        PhysicalKey::C => HostKey::C,
        PhysicalKey::D => HostKey::D,
        PhysicalKey::E => HostKey::E,
        PhysicalKey::F => HostKey::F,
        PhysicalKey::G => HostKey::G,
        PhysicalKey::H => HostKey::H,
        PhysicalKey::I => HostKey::I,
        PhysicalKey::J => HostKey::J,
        PhysicalKey::K => HostKey::K,
        PhysicalKey::L => HostKey::L,
        PhysicalKey::M => HostKey::M,
        PhysicalKey::N => HostKey::N,
        PhysicalKey::O => HostKey::O,
        PhysicalKey::P => HostKey::P,
        PhysicalKey::Q => HostKey::Q,
        PhysicalKey::R => HostKey::R,
        PhysicalKey::S => HostKey::S,
        PhysicalKey::T => HostKey::T,
        PhysicalKey::U => HostKey::U,
        PhysicalKey::V => HostKey::V,
        PhysicalKey::W => HostKey::W,
        PhysicalKey::X => HostKey::X,
        PhysicalKey::Y => HostKey::Y,
        PhysicalKey::Z => HostKey::Z,
        PhysicalKey::Digit0 => HostKey::Digit0,
        PhysicalKey::Digit1 => HostKey::Digit1,
        PhysicalKey::Digit2 => HostKey::Digit2,
        PhysicalKey::Digit3 => HostKey::Digit3,
        PhysicalKey::Digit4 => HostKey::Digit4,
        PhysicalKey::Digit5 => HostKey::Digit5,
        PhysicalKey::Digit6 => HostKey::Digit6,
        PhysicalKey::Digit7 => HostKey::Digit7,
        PhysicalKey::Digit8 => HostKey::Digit8,
        PhysicalKey::Digit9 => HostKey::Digit9,
        PhysicalKey::Minus => HostKey::Minus,
        PhysicalKey::Equal => HostKey::Equal,
        PhysicalKey::LeftBracket => HostKey::LeftBracket,
        PhysicalKey::RightBracket => HostKey::RightBracket,
        PhysicalKey::Backslash => HostKey::Backslash,
        PhysicalKey::Semicolon => HostKey::Semicolon,
        PhysicalKey::Quote => HostKey::Quote,
        PhysicalKey::Grave => HostKey::Grave,
        PhysicalKey::Comma => HostKey::Comma,
        PhysicalKey::Period => HostKey::Period,
        PhysicalKey::Slash => HostKey::Slash,
        PhysicalKey::Enter => HostKey::Return,
        PhysicalKey::Tab => HostKey::Tab,
        PhysicalKey::Space => HostKey::Space,
        PhysicalKey::Backspace => HostKey::Backspace,
        PhysicalKey::Escape => HostKey::Escape,
        PhysicalKey::CapsLock => HostKey::CapsLock,
        PhysicalKey::LeftShift => HostKey::LeftShift,
        PhysicalKey::RightShift => HostKey::RightShift,
        PhysicalKey::LeftControl => HostKey::LeftControl,
        PhysicalKey::RightControl => HostKey::RightControl,
        PhysicalKey::LeftAlt => HostKey::LeftOption,
        PhysicalKey::RightAlt => HostKey::RightOption,
        PhysicalKey::LeftSuper => HostKey::LeftCommand,
        PhysicalKey::RightSuper => HostKey::RightCommand,
        PhysicalKey::ArrowLeft => HostKey::LeftArrow,
        PhysicalKey::ArrowRight => HostKey::RightArrow,
        PhysicalKey::ArrowDown => HostKey::DownArrow,
        PhysicalKey::ArrowUp => HostKey::UpArrow,
        PhysicalKey::F1 => HostKey::F1,
        PhysicalKey::F2 => HostKey::F2,
        PhysicalKey::F3 => HostKey::F3,
        PhysicalKey::F4 => HostKey::F4,
        PhysicalKey::F5 => HostKey::F5,
        PhysicalKey::F6 => HostKey::F6,
        PhysicalKey::F7 => HostKey::F7,
        PhysicalKey::F8 => HostKey::F8,
        PhysicalKey::F9 => HostKey::F9,
        PhysicalKey::F10 => HostKey::F10,
        PhysicalKey::F11 => HostKey::F11,
        PhysicalKey::F12 => HostKey::F12,
        PhysicalKey::PrintScreen => HostKey::F13,
        PhysicalKey::ScrollLock => HostKey::F14,
        PhysicalKey::Pause => HostKey::F15,
        PhysicalKey::Insert => HostKey::Help,
        PhysicalKey::Home => HostKey::Home,
        PhysicalKey::PageUp => HostKey::PageUp,
        PhysicalKey::Delete => HostKey::ForwardDelete,
        PhysicalKey::End => HostKey::End,
        PhysicalKey::PageDown => HostKey::PageDown,
        PhysicalKey::NumLock => HostKey::Clear,
        PhysicalKey::Numpad0 => HostKey::Numpad0,
        PhysicalKey::Numpad1 => HostKey::Numpad1,
        PhysicalKey::Numpad2 => HostKey::Numpad2,
        PhysicalKey::Numpad3 => HostKey::Numpad3,
        PhysicalKey::Numpad4 => HostKey::Numpad4,
        PhysicalKey::Numpad5 => HostKey::Numpad5,
        PhysicalKey::Numpad6 => HostKey::Numpad6,
        PhysicalKey::Numpad7 => HostKey::Numpad7,
        PhysicalKey::Numpad8 => HostKey::Numpad8,
        PhysicalKey::Numpad9 => HostKey::Numpad9,
        PhysicalKey::NumpadDecimal => HostKey::NumpadDecimal,
        PhysicalKey::NumpadMultiply => HostKey::NumpadMultiply,
        PhysicalKey::NumpadAdd => HostKey::NumpadPlus,
        PhysicalKey::NumpadSubtract => HostKey::NumpadMinus,
        PhysicalKey::NumpadDivide => HostKey::NumpadDivide,
        PhysicalKey::NumpadEnter => HostKey::NumpadEnter,
        PhysicalKey::NumpadEqual => HostKey::NumpadEqual,
    }
}

/// Outcome of processing a key transition while input capture is active.
#[derive(Debug, PartialEq, Eq)]
pub enum CaptureKeyAction {
    /// Forward these host input events to the active VM.
    Forward(Vec<HostInputEvent>),
    /// Release input capture after forwarding these key-up cleanup events.
    ReleaseCapture(Vec<HostInputEvent>),
}

/// Tracks active input capture, held physical keys, and subpixel relative mouse accumulation.
#[derive(Debug, Default)]
pub struct InputCapture {
    captured: bool,
    ctrl_left: bool,
    ctrl_right: bool,
    alt_left: bool,
    alt_right: bool,
    held_guest_keys: Vec<HostKey>,
    mouse_rem_x: f64,
    mouse_rem_y: f64,
}

impl InputCapture {
    pub fn is_captured(&self) -> bool {
        self.captured
    }

    /// Toggles capture mode, emitting key-up events for any still-held guest keys on release.
    pub fn set_captured(&mut self, enable: bool) -> Vec<HostInputEvent> {
        if self.captured == enable {
            return Vec::new();
        }
        self.captured = enable;
        self.ctrl_left = false;
        self.ctrl_right = false;
        self.alt_left = false;
        self.alt_right = false;
        self.mouse_rem_x = 0.0;
        self.mouse_rem_y = 0.0;

        if enable {
            Vec::new()
        } else {
            self.release_all_held()
        }
    }

    fn release_all_held(&mut self) -> Vec<HostInputEvent> {
        self.held_guest_keys
            .drain(..)
            .map(|key| HostInputEvent::Key {
                key,
                pressed: false,
            })
            .collect()
    }

    /// Processes a physical key transition while captured, intercepting `Ctrl+Alt+G` to release.
    pub fn on_key(&mut self, key: PhysicalKey, pressed: bool) -> CaptureKeyAction {
        match key {
            PhysicalKey::LeftControl => self.ctrl_left = pressed,
            PhysicalKey::RightControl => self.ctrl_right = pressed,
            PhysicalKey::LeftAlt => self.alt_left = pressed,
            PhysicalKey::RightAlt => self.alt_right = pressed,
            _ => {}
        }

        if !self.captured {
            return CaptureKeyAction::Forward(Vec::new());
        }

        let ctrl_held = self.ctrl_left || self.ctrl_right;
        let alt_held = self.alt_left || self.alt_right;
        if pressed && key == PhysicalKey::G && ctrl_held && alt_held {
            let released = self.set_captured(false);
            return CaptureKeyAction::ReleaseCapture(released);
        }

        let host_key = map_physical_key(key);
        if pressed {
            if !self.held_guest_keys.contains(&host_key) {
                self.held_guest_keys.push(host_key);
            }
        } else {
            self.held_guest_keys.retain(|&k| k != host_key);
        }
        CaptureKeyAction::Forward(vec![HostInputEvent::Key {
            key: host_key,
            pressed,
        }])
    }

    /// Accumulates fractional host mouse deltas into integer guest [`HostInputEvent::MouseMove`].
    pub fn on_mouse_motion(&mut self, dx: f64, dy: f64) -> Option<HostInputEvent> {
        if !self.captured {
            return None;
        }
        self.mouse_rem_x += dx;
        self.mouse_rem_y += dy;
        let ix = self.mouse_rem_x.trunc() as i32;
        let iy = self.mouse_rem_y.trunc() as i32;
        if ix == 0 && iy == 0 {
            return None;
        }
        self.mouse_rem_x -= f64::from(ix);
        self.mouse_rem_y -= f64::from(iy);
        Some(HostInputEvent::MouseMove {
            dx: ix.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16,
            dy: iy.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16,
        })
    }

    pub fn on_mouse_button(&self, button: MouseButton, pressed: bool) -> Option<HostInputEvent> {
        self.captured
            .then_some(HostInputEvent::MouseButton { button, pressed })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ctrl_alt_g_releases_capture_and_all_held_keys() {
        let mut cap = InputCapture::default();
        assert!(cap.set_captured(true).is_empty());

        let _ = cap.on_key(PhysicalKey::LeftControl, true);
        let _ = cap.on_key(PhysicalKey::LeftAlt, true);
        let action = cap.on_key(PhysicalKey::G, true);

        match action {
            CaptureKeyAction::ReleaseCapture(events) => {
                assert!(!cap.is_captured());
                assert!(events.contains(&HostInputEvent::Key {
                    key: HostKey::LeftControl,
                    pressed: false,
                }));
                assert!(events.contains(&HostInputEvent::Key {
                    key: HostKey::LeftOption,
                    pressed: false,
                }));
            }
            CaptureKeyAction::Forward(_) => panic!("Ctrl+Alt+G must release capture"),
        }
    }

    #[test]
    fn mouse_motion_accumulates_subpixel_deltas_only_while_captured() {
        let mut cap = InputCapture::default();
        assert_eq!(cap.on_mouse_motion(10.0, 10.0), None);
        cap.set_captured(true);
        assert_eq!(cap.on_mouse_motion(0.4, -0.4), None);
        assert_eq!(
            cap.on_mouse_motion(0.7, -0.8),
            Some(HostInputEvent::MouseMove { dx: 1, dy: -1 })
        );
    }
}
