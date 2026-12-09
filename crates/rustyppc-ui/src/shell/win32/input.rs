//! Win32 Raw Input mouse reader, Set 1 hardware scan-code mapper, and capture-scoped `Win` key hook.

use std::sync::atomic::{AtomicIsize, Ordering};

use rustyppc_ui::core::keymap::PhysicalKey;
use windows::Win32::Foundation::{HWND, LPARAM, LRESULT, RECT, WPARAM};
use windows::Win32::UI::Input::KeyboardAndMouse::{VK_LWIN, VK_RWIN};
use windows::Win32::UI::Input::{
    GetRawInputData, HRAWINPUT, MOUSE_MOVE_ABSOLUTE, RAWINPUT, RAWINPUTDEVICE, RAWINPUTHEADER,
    RID_INPUT, RIM_TYPEMOUSE, RegisterRawInputDevices,
};
use windows::Win32::UI::WindowsAndMessaging::{
    CallNextHookEx, ClipCursor, GetForegroundWindow, HHOOK, KBDLLHOOKSTRUCT, PostMessageW,
    SetWindowsHookExW, ShowCursor, UnhookWindowsHookEx, WH_KEYBOARD_LL, WM_APP, WM_KEYDOWN,
    WM_SYSKEYDOWN,
};

/// Private message posted by the capture-scoped `WH_KEYBOARD_LL` hook for `LWin`/`RWin`.
///
/// `wparam`: `0` = Left Win, `1` = Right Win; `lparam`: `1` = pressed, `0` = released.
pub const WM_APP_WINKEY: u32 = WM_APP + 2;

static HOOK_TARGET_HWND: AtomicIsize = AtomicIsize::new(0);

/// Registers the window to receive Win32 Raw Input relative mouse packets (`WM_INPUT`).
pub fn register_raw_mouse(hwnd: HWND) {
    let rid = RAWINPUTDEVICE {
        usUsagePage: 0x01, // HID_USAGE_PAGE_GENERIC
        usUsage: 0x02,     // HID_USAGE_GENERIC_MOUSE
        dwFlags: Default::default(),
        hwndTarget: hwnd,
    };
    // SAFETY: `rid` is a valid single-element `RAWINPUTDEVICE` slice.
    unsafe {
        let _ = RegisterRawInputDevices(&[rid], std::mem::size_of::<RAWINPUTDEVICE>() as u32);
    }
}

/// Extracts relative mouse movement `(dx, dy)` from a `WM_INPUT` message's `lparam`.
pub fn read_raw_mouse_delta(lparam: LPARAM) -> Option<(i32, i32)> {
    let mut raw = RAWINPUT::default();
    let mut size = std::mem::size_of::<RAWINPUT>() as u32;
    // SAFETY: `raw` is sized to hold the full `RAWINPUT` union.
    let copied = unsafe {
        GetRawInputData(
            HRAWINPUT(lparam.0 as *mut std::ffi::c_void),
            RID_INPUT,
            Some((&raw mut raw).cast()),
            &raw mut size,
            std::mem::size_of::<RAWINPUTHEADER>() as u32,
        )
    };
    if copied == u32::MAX || raw.header.dwType != RIM_TYPEMOUSE.0 {
        return None;
    }
    // SAFETY: Verified `dwType == RIM_TYPEMOUSE` above.
    let mouse = unsafe { raw.data.mouse };
    if (mouse.usFlags.0 & MOUSE_MOVE_ABSOLUTE.0) != 0 {
        return None;
    }
    let dx = mouse.lLastX;
    let dy = mouse.lLastY;
    if dx == 0 && dy == 0 {
        None
    } else {
        Some((dx, dy))
    }
}

/// Extracts `(scancode, extended, is_repeat)` from a Win32 key message `lparam`.
pub const fn decode_key_lparam(lparam: LPARAM) -> (u8, bool, bool) {
    let bits = lparam.0 as usize;
    let scancode = ((bits >> 16) & 0xFF) as u8;
    let extended = ((bits >> 24) & 1) != 0;
    let repeat = ((bits >> 30) & 1) != 0;
    (scancode, extended, repeat)
}

/// Maps a Win32 Set 1 hardware scan code + `E0` extended flag into a layout-independent [`PhysicalKey`].
pub const fn scancode_to_physical_key(scancode: u8, extended: bool) -> Option<PhysicalKey> {
    if extended {
        match scancode {
            0x1C => Some(PhysicalKey::NumpadEnter),
            0x1D => Some(PhysicalKey::RightControl),
            0x35 => Some(PhysicalKey::NumpadDivide),
            0x37 => Some(PhysicalKey::PrintScreen),
            0x38 => Some(PhysicalKey::RightAlt),
            0x45 => Some(PhysicalKey::NumLock),
            0x47 => Some(PhysicalKey::Home),
            0x48 => Some(PhysicalKey::ArrowUp),
            0x49 => Some(PhysicalKey::PageUp),
            0x4B => Some(PhysicalKey::ArrowLeft),
            0x4D => Some(PhysicalKey::ArrowRight),
            0x4F => Some(PhysicalKey::End),
            0x50 => Some(PhysicalKey::ArrowDown),
            0x51 => Some(PhysicalKey::PageDown),
            0x52 => Some(PhysicalKey::Insert),
            0x53 => Some(PhysicalKey::Delete),
            0x5B => Some(PhysicalKey::LeftSuper),
            0x5C => Some(PhysicalKey::RightSuper),
            _ => None,
        }
    } else {
        match scancode {
            0x01 => Some(PhysicalKey::Escape),
            0x02 => Some(PhysicalKey::Digit1),
            0x03 => Some(PhysicalKey::Digit2),
            0x04 => Some(PhysicalKey::Digit3),
            0x05 => Some(PhysicalKey::Digit4),
            0x06 => Some(PhysicalKey::Digit5),
            0x07 => Some(PhysicalKey::Digit6),
            0x08 => Some(PhysicalKey::Digit7),
            0x09 => Some(PhysicalKey::Digit8),
            0x0A => Some(PhysicalKey::Digit9),
            0x0B => Some(PhysicalKey::Digit0),
            0x0C => Some(PhysicalKey::Minus),
            0x0D => Some(PhysicalKey::Equal),
            0x0E => Some(PhysicalKey::Backspace),
            0x0F => Some(PhysicalKey::Tab),
            0x10 => Some(PhysicalKey::Q),
            0x11 => Some(PhysicalKey::W),
            0x12 => Some(PhysicalKey::E),
            0x13 => Some(PhysicalKey::R),
            0x14 => Some(PhysicalKey::T),
            0x15 => Some(PhysicalKey::Y),
            0x16 => Some(PhysicalKey::U),
            0x17 => Some(PhysicalKey::I),
            0x18 => Some(PhysicalKey::O),
            0x19 => Some(PhysicalKey::P),
            0x1A => Some(PhysicalKey::LeftBracket),
            0x1B => Some(PhysicalKey::RightBracket),
            0x1C => Some(PhysicalKey::Enter),
            0x1D => Some(PhysicalKey::LeftControl),
            0x1E => Some(PhysicalKey::A),
            0x1F => Some(PhysicalKey::S),
            0x20 => Some(PhysicalKey::D),
            0x21 => Some(PhysicalKey::F),
            0x22 => Some(PhysicalKey::G),
            0x23 => Some(PhysicalKey::H),
            0x24 => Some(PhysicalKey::J),
            0x25 => Some(PhysicalKey::K),
            0x26 => Some(PhysicalKey::L),
            0x27 => Some(PhysicalKey::Semicolon),
            0x28 => Some(PhysicalKey::Quote),
            0x29 => Some(PhysicalKey::Grave),
            0x2A => Some(PhysicalKey::LeftShift),
            0x2B => Some(PhysicalKey::Backslash),
            0x2C => Some(PhysicalKey::Z),
            0x2D => Some(PhysicalKey::X),
            0x2E => Some(PhysicalKey::C),
            0x2F => Some(PhysicalKey::V),
            0x30 => Some(PhysicalKey::B),
            0x31 => Some(PhysicalKey::N),
            0x32 => Some(PhysicalKey::M),
            0x33 => Some(PhysicalKey::Comma),
            0x34 => Some(PhysicalKey::Period),
            0x35 => Some(PhysicalKey::Slash),
            0x36 => Some(PhysicalKey::RightShift),
            0x37 => Some(PhysicalKey::NumpadMultiply),
            0x38 => Some(PhysicalKey::LeftAlt),
            0x39 => Some(PhysicalKey::Space),
            0x3A => Some(PhysicalKey::CapsLock),
            0x3B => Some(PhysicalKey::F1),
            0x3C => Some(PhysicalKey::F2),
            0x3D => Some(PhysicalKey::F3),
            0x3E => Some(PhysicalKey::F4),
            0x3F => Some(PhysicalKey::F5),
            0x40 => Some(PhysicalKey::F6),
            0x41 => Some(PhysicalKey::F7),
            0x42 => Some(PhysicalKey::F8),
            0x43 => Some(PhysicalKey::F9),
            0x44 => Some(PhysicalKey::F10),
            0x45 => Some(PhysicalKey::Pause),
            0x46 => Some(PhysicalKey::ScrollLock),
            0x47 => Some(PhysicalKey::Numpad7),
            0x48 => Some(PhysicalKey::Numpad8),
            0x49 => Some(PhysicalKey::Numpad9),
            0x4A => Some(PhysicalKey::NumpadSubtract),
            0x4B => Some(PhysicalKey::Numpad4),
            0x4C => Some(PhysicalKey::Numpad5),
            0x4D => Some(PhysicalKey::Numpad6),
            0x4E => Some(PhysicalKey::NumpadAdd),
            0x4F => Some(PhysicalKey::Numpad1),
            0x50 => Some(PhysicalKey::Numpad2),
            0x51 => Some(PhysicalKey::Numpad3),
            0x52 => Some(PhysicalKey::Numpad0),
            0x53 => Some(PhysicalKey::NumpadDecimal),
            0x57 => Some(PhysicalKey::F11),
            0x58 => Some(PhysicalKey::F12),
            0x59 => Some(PhysicalKey::NumpadEqual),
            _ => None,
        }
    }
}

/// RAII guard for active mouse/keyboard capture: clips & hides cursor and installs a temporary
/// `WH_KEYBOARD_LL` hook that routes `LWin`/`RWin` to Mac `Command` without opening the Start Menu.
#[derive(Default)]
pub struct CaptureGuard {
    active: bool,
    hook: Option<HHOOK>,
}

impl CaptureGuard {
    pub fn is_active(&self) -> bool {
        self.active
    }

    pub fn enter(&mut self, hwnd: HWND, clip_screen_rect: RECT) {
        if self.active {
            // Update clip rect if display moved/resized while captured.
            // SAFETY: Valid screen-space `RECT`.
            unsafe {
                let _ = ClipCursor(Some(&raw const clip_screen_rect));
            }
            return;
        }
        HOOK_TARGET_HWND.store(hwnd.0 as isize, Ordering::Release);
        // SAFETY: Low-level keyboard hook installed strictly while capture is active and removed in `leave`/`Drop`.
        unsafe {
            if let Ok(h) = SetWindowsHookExW(WH_KEYBOARD_LL, Some(ll_keyboard_proc), None, 0) {
                self.hook = Some(h);
            }
            let _ = ClipCursor(Some(&raw const clip_screen_rect));
            ShowCursor(false);
        }
        self.active = true;
    }

    pub fn leave(&mut self) {
        if !self.active {
            return;
        }
        self.active = false;
        HOOK_TARGET_HWND.store(0, Ordering::Release);
        // SAFETY: Pairs cleanly with `enter()`.
        unsafe {
            if let Some(h) = self.hook.take() {
                let _ = UnhookWindowsHookEx(h);
            }
            let _ = ClipCursor(None);
            ShowCursor(true);
        }
    }
}

impl Drop for CaptureGuard {
    fn drop(&mut self) {
        self.leave();
    }
}

unsafe extern "system" fn ll_keyboard_proc(code: i32, wparam: WPARAM, lparam: LPARAM) -> LRESULT {
    if code >= 0 {
        let target_raw = HOOK_TARGET_HWND.load(Ordering::Acquire);
        if target_raw != 0 {
            let target = HWND(target_raw as *mut std::ffi::c_void);
            // SAFETY: `lparam` points to `KBDLLHOOKSTRUCT` when `code >= 0`.
            unsafe {
                let kb = &*(lparam.0 as *const KBDLLHOOKSTRUCT);
                let is_lwin = kb.vkCode == u32::from(VK_LWIN.0);
                let is_rwin = kb.vkCode == u32::from(VK_RWIN.0);
                if (is_lwin || is_rwin) && GetForegroundWindow() == target {
                    let msg = wparam.0 as u32;
                    let pressed = msg == WM_KEYDOWN || msg == WM_SYSKEYDOWN;
                    let _ = PostMessageW(
                        Some(target),
                        WM_APP_WINKEY,
                        WPARAM(usize::from(is_rwin)),
                        LPARAM(isize::from(pressed)),
                    );
                    return LRESULT(1);
                }
            }
        }
    }
    // SAFETY: Standard Win32 hook chain continuation.
    unsafe { CallNextHookEx(None, code, wparam, lparam) }
}
