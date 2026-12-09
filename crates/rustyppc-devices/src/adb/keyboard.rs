//! Apple Extended Keyboard (`ADB` default address `$02`, `GMFH2 Tables 8-9..8-11 & Fig 8-10`).

use std::collections::VecDeque;

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::adb::{AdbDevice, default_addr, encode_register_3, special_handler};
use crate::input::{HostInputEvent, HostKey};

const HANDLER_STANDARD: u8 = 0x02;
const HANDLER_EXTENDED: u8 = 0x03;
const MAX_KEY_QUEUE: usize = 64;
const ADB_POWER_CODE: u8 = 0x7F;
const ADB_NO_KEY: u8 = 0xFF;

/// Apple Extended Keyboard attached to an [`crate::adb::AdbBus`].
pub struct AdbKeyboard {
    address: u8,
    handler_id: u8,
    srq_enabled: bool,
    collided: bool,
    /// Active-low modifier and LED state for `Register 2` (`0` = pressed / LED on).
    reg2_modifiers: u16,
    /// Active-low LED bits `2..=0` (Scroll Lock, Caps Lock, Num Lock).
    leds: u8,
    /// Queued 8-bit `ADB` key transition codes (`bit 7 = 0` down, `bit 7 = 1` up).
    queue: VecDeque<u8>,
    /// Separate tracking of left/right paired modifiers so releasing one keeps the other active.
    left_shift: bool,
    right_shift: bool,
    left_control: bool,
    right_control: bool,
    left_option: bool,
    right_option: bool,
    left_command: bool,
    right_command: bool,
    delete_down: bool,
    caps_lock_down: bool,
    power_down: bool,
    num_lock_down: bool,
    scroll_lock_down: bool,
}

impl Default for AdbKeyboard {
    fn default() -> Self {
        Self::new()
    }
}

impl AdbKeyboard {
    pub fn new() -> Self {
        Self {
            address: default_addr::KEYBOARD,
            handler_id: HANDLER_STANDARD,
            srq_enabled: true,
            collided: false,
            reg2_modifiers: 0xFFFF,
            leds: 0x07,
            queue: VecDeque::with_capacity(MAX_KEY_QUEUE),
            left_shift: false,
            right_shift: false,
            left_control: false,
            right_control: false,
            left_option: false,
            right_option: false,
            left_command: false,
            right_command: false,
            delete_down: false,
            caps_lock_down: false,
            power_down: false,
            num_lock_down: false,
            scroll_lock_down: false,
        }
    }

    /// Returns the current active-low LED bits (`bit 0 = Num, bit 1 = Caps, bit 2 = Scroll`).
    pub fn leds(&self) -> u8 {
        self.leds
    }

    fn push_code(&mut self, code: u8) {
        if self.queue.len() < MAX_KEY_QUEUE {
            self.queue.push_back(code);
        }
    }

    fn update_modifier_state(&mut self, key: HostKey, pressed: bool) {
        match key {
            HostKey::LeftShift => self.left_shift = pressed,
            HostKey::RightShift => self.right_shift = pressed,
            HostKey::LeftControl => self.left_control = pressed,
            HostKey::RightControl => self.right_control = pressed,
            HostKey::LeftOption => self.left_option = pressed,
            HostKey::RightOption => self.right_option = pressed,
            HostKey::LeftCommand => self.left_command = pressed,
            HostKey::RightCommand => self.right_command = pressed,
            HostKey::Backspace => self.delete_down = pressed,
            HostKey::CapsLock => self.caps_lock_down = pressed,
            HostKey::Power => self.power_down = pressed,
            HostKey::Clear => self.num_lock_down = pressed,
            HostKey::F14 => self.scroll_lock_down = pressed,
            _ => return,
        }
        self.recompute_reg2();
    }

    fn recompute_reg2(&mut self) {
        // `GMFH2 Table 8-11`: bit = 0 indicates key down or LED on.
        let mut reg = 0xFFFFu16;
        if self.delete_down {
            reg &= !(1 << 14);
        }
        if self.caps_lock_down {
            reg &= !(1 << 13);
        }
        if self.power_down {
            reg &= !(1 << 12);
        }
        if self.left_control || self.right_control {
            reg &= !(1 << 11);
        }
        if self.left_shift || self.right_shift {
            reg &= !(1 << 10);
        }
        if self.left_option || self.right_option {
            reg &= !(1 << 9);
        }
        if self.left_command || self.right_command {
            reg &= !(1 << 8);
        }
        if self.num_lock_down {
            reg &= !(1 << 7);
        }
        if self.scroll_lock_down {
            reg &= !(1 << 6);
        }
        reg = (reg & !0x0007) | u16::from(self.leds & 0x07);
        self.reg2_modifiers = reg;
    }

    /// Translates a [`HostKey`] into the 7-bit `ADB` key-down transition code
    /// (`GMFH2 Fig 8-10 & Table 8-9`).
    fn adb_keycode(&self, key: HostKey) -> u8 {
        let ext = self.handler_id == HANDLER_EXTENDED;
        match key {
            HostKey::A => 0x00,
            HostKey::S => 0x01,
            HostKey::D => 0x02,
            HostKey::F => 0x03,
            HostKey::H => 0x04,
            HostKey::G => 0x05,
            HostKey::Z => 0x06,
            HostKey::X => 0x07,
            HostKey::C => 0x08,
            HostKey::V => 0x09,
            HostKey::B => 0x0B,
            HostKey::Q => 0x0C,
            HostKey::W => 0x0D,
            HostKey::E => 0x0E,
            HostKey::R => 0x0F,
            HostKey::Y => 0x10,
            HostKey::T => 0x11,
            HostKey::Digit1 => 0x12,
            HostKey::Digit2 => 0x13,
            HostKey::Digit3 => 0x14,
            HostKey::Digit4 => 0x15,
            HostKey::Digit6 => 0x16,
            HostKey::Digit5 => 0x17,
            HostKey::Equal => 0x18,
            HostKey::Digit9 => 0x19,
            HostKey::Digit7 => 0x1A,
            HostKey::Minus => 0x1B,
            HostKey::Digit8 => 0x1C,
            HostKey::Digit0 => 0x1D,
            HostKey::RightBracket => 0x1E,
            HostKey::O => 0x1F,
            HostKey::U => 0x20,
            HostKey::LeftBracket => 0x21,
            HostKey::I => 0x22,
            HostKey::P => 0x23,
            HostKey::Return => 0x24,
            HostKey::L => 0x25,
            HostKey::J => 0x26,
            HostKey::Quote => 0x27,
            HostKey::K => 0x28,
            HostKey::Semicolon => 0x29,
            HostKey::Backslash => 0x2A,
            HostKey::Comma => 0x2B,
            HostKey::Slash => 0x2C,
            HostKey::N => 0x2D,
            HostKey::M => 0x2E,
            HostKey::Period => 0x2F,
            HostKey::Tab => 0x30,
            HostKey::Space => 0x31,
            HostKey::Grave => 0x32,
            HostKey::Backspace => 0x33,
            HostKey::Escape => 0x35,
            HostKey::LeftControl => 0x36,
            HostKey::RightControl => {
                if ext {
                    0x7D
                } else {
                    0x36
                }
            }
            HostKey::LeftCommand | HostKey::RightCommand => 0x37,
            HostKey::LeftShift => 0x38,
            HostKey::RightShift => {
                if ext {
                    0x7B
                } else {
                    0x38
                }
            }
            HostKey::CapsLock => 0x39,
            HostKey::LeftOption => 0x3A,
            HostKey::RightOption => {
                if ext {
                    0x7C
                } else {
                    0x3A
                }
            }
            HostKey::LeftArrow => 0x3B,
            HostKey::RightArrow => 0x3C,
            HostKey::DownArrow => 0x3D,
            HostKey::UpArrow => 0x3E,
            HostKey::NumpadDecimal => 0x41,
            HostKey::NumpadMultiply => 0x43,
            HostKey::NumpadPlus => 0x45,
            HostKey::Clear => 0x47,
            HostKey::NumpadDivide => 0x4B,
            HostKey::NumpadEnter => 0x4C,
            HostKey::NumpadMinus => 0x4E,
            HostKey::NumpadEqual => 0x51,
            HostKey::Numpad0 => 0x52,
            HostKey::Numpad1 => 0x53,
            HostKey::Numpad2 => 0x54,
            HostKey::Numpad3 => 0x55,
            HostKey::Numpad4 => 0x56,
            HostKey::Numpad5 => 0x57,
            HostKey::Numpad6 => 0x58,
            HostKey::Numpad7 => 0x59,
            HostKey::Numpad8 => 0x5B,
            HostKey::Numpad9 => 0x5C,
            HostKey::F5 => 0x60,
            HostKey::F6 => 0x61,
            HostKey::F7 => 0x62,
            HostKey::F3 => 0x63,
            HostKey::F8 => 0x64,
            HostKey::F9 => 0x65,
            HostKey::F11 => 0x67,
            HostKey::F13 => 0x69,
            HostKey::F14 => 0x6B,
            HostKey::F10 => 0x6D,
            HostKey::F12 => 0x6F,
            HostKey::F15 => 0x71,
            HostKey::Help => 0x72,
            HostKey::Home => 0x73,
            HostKey::PageUp => 0x74,
            HostKey::ForwardDelete => 0x75,
            HostKey::F4 => 0x76,
            HostKey::End => 0x77,
            HostKey::F2 => 0x78,
            HostKey::PageDown => 0x79,
            HostKey::F1 => 0x7A,
            HostKey::Power => ADB_POWER_CODE,
        }
    }
}

impl AdbDevice for AdbKeyboard {
    fn default_address(&self) -> u8 {
        default_addr::KEYBOARD
    }

    fn address(&self) -> u8 {
        self.address
    }

    fn srq_enabled(&self) -> bool {
        self.srq_enabled
    }

    fn has_pending_data(&self) -> bool {
        !self.queue.is_empty()
    }

    fn set_collision(&mut self, collided: bool) {
        self.collided = collided;
    }

    fn reset(&mut self) {
        self.address = default_addr::KEYBOARD;
        self.handler_id = HANDLER_STANDARD;
        self.srq_enabled = true;
        self.collided = false;
        self.leds = 0x07;
        // Preserve physically held keys across `SendReset` so startup key combos (such as
        // `Command+Option+O+F` or `Command+Option+P+R`) remain observable during firmware init.
        self.recompute_reg2();
    }

    fn flush(&mut self) {
        self.queue.clear();
    }

    fn talk(&mut self, reg: u8, out: &mut Vec<u8>) -> bool {
        match reg {
            0 => {
                let Some(first) = self.queue.pop_front() else {
                    return false;
                };
                if first == ADB_POWER_CODE {
                    out.extend_from_slice(&[ADB_POWER_CODE, ADB_POWER_CODE]);
                    return true;
                }
                if first == (ADB_POWER_CODE | 0x80) {
                    out.extend_from_slice(&[ADB_NO_KEY, ADB_NO_KEY]);
                    return true;
                }
                let second = if matches!(
                    self.queue.front().copied(),
                    Some(ADB_POWER_CODE) | Some(0xFF)
                ) {
                    ADB_NO_KEY
                } else {
                    self.queue.pop_front().unwrap_or(ADB_NO_KEY)
                };
                out.extend_from_slice(&[first, second]);
                true
            }
            2 => {
                out.extend_from_slice(&self.reg2_modifiers.to_be_bytes());
                true
            }
            3 => {
                let r3 = encode_register_3(self.address, self.srq_enabled, true, self.handler_id);
                out.extend_from_slice(&r3);
                true
            }
            _ => false,
        }
    }

    fn listen(&mut self, reg: u8, data: &[u8]) {
        match reg {
            2 if data.len() >= 2 => {
                self.leds = data[1] & 0x07;
                self.recompute_reg2();
            }
            3 if data.len() >= 2 => {
                let new_addr = data[0] & 0x0F;
                let new_srq = (data[0] & 0x20) != 0;
                let handler = data[1];
                match handler {
                    special_handler::CHANGE_ADDR_AND_SRQ => {
                        self.address = new_addr;
                        self.srq_enabled = new_srq;
                    }
                    special_handler::CHANGE_ADDR_NO_COLLISION => {
                        if !self.collided {
                            self.address = new_addr;
                        }
                        self.collided = false;
                    }
                    special_handler::CHANGE_ADDR_IF_ACTIVATOR | special_handler::SELF_TEST => {}
                    HANDLER_STANDARD | HANDLER_EXTENDED => {
                        self.handler_id = handler;
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    fn inject_input(&mut self, event: HostInputEvent) -> bool {
        let HostInputEvent::Key { key, pressed } = event else {
            return false;
        };
        self.update_modifier_state(key, pressed);
        let code = self.adb_keycode(key);
        let wire_byte = if pressed { code } else { code | 0x80 };
        self.push_code(wire_byte);
        true
    }
}

impl Snapshotable for AdbKeyboard {
    fn snapshot_id(&self) -> &'static str {
        "adb.keyboard"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.address)?;
        writer.write_u8(self.handler_id)?;
        writer.write_bool(self.srq_enabled)?;
        writer.write_bool(self.collided)?;
        writer.write_u8(self.leds)?;
        let q: Vec<u8> = self.queue.iter().copied().collect();
        writer.write_bytes(&q)?;
        let flags: u16 = u16::from(self.left_shift)
            | (u16::from(self.right_shift) << 1)
            | (u16::from(self.left_control) << 2)
            | (u16::from(self.right_control) << 3)
            | (u16::from(self.left_option) << 4)
            | (u16::from(self.right_option) << 5)
            | (u16::from(self.left_command) << 6)
            | (u16::from(self.right_command) << 7)
            | (u16::from(self.delete_down) << 8)
            | (u16::from(self.caps_lock_down) << 9)
            | (u16::from(self.power_down) << 10)
            | (u16::from(self.num_lock_down) << 11)
            | (u16::from(self.scroll_lock_down) << 12);
        writer.write_u16(flags)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.address = reader.read_u8()? & 0x0F;
        self.handler_id = reader.read_u8()?;
        self.srq_enabled = reader.read_bool()?;
        self.collided = reader.read_bool()?;
        self.leds = reader.read_u8()? & 0x07;
        let q = reader.read_bytes()?;
        self.queue.clear();
        self.queue.extend(q.into_iter().take(MAX_KEY_QUEUE));
        let flags = reader.read_u16()?;
        self.left_shift = (flags & (1 << 0)) != 0;
        self.right_shift = (flags & (1 << 1)) != 0;
        self.left_control = (flags & (1 << 2)) != 0;
        self.right_control = (flags & (1 << 3)) != 0;
        self.left_option = (flags & (1 << 4)) != 0;
        self.right_option = (flags & (1 << 5)) != 0;
        self.left_command = (flags & (1 << 6)) != 0;
        self.right_command = (flags & (1 << 7)) != 0;
        self.delete_down = (flags & (1 << 8)) != 0;
        self.caps_lock_down = (flags & (1 << 9)) != 0;
        self.power_down = (flags & (1 << 10)) != 0;
        self.num_lock_down = (flags & (1 << 11)) != 0;
        self.scroll_lock_down = (flags & (1 << 12)) != 0;
        self.recompute_reg2();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keyboard_encodes_reg0_transitions_reg2_modifiers_and_handler3_right_keys() {
        let mut kbd = AdbKeyboard::new();

        // Hold Command + Option + O + F (Open Firmware boot chord).
        for key in [
            HostKey::LeftCommand,
            HostKey::LeftOption,
            HostKey::O,
            HostKey::F,
        ] {
            assert!(kbd.inject_input(HostInputEvent::Key { key, pressed: true }));
        }

        // Reg 2 bits 8 (Command) and 9 (Option) are active-low (0).
        let mut r2 = Vec::new();
        assert!(kbd.talk(2, &mut r2));
        assert_eq!(u16::from_be_bytes([r2[0], r2[1]]), 0xFCFF);

        // Reg 0 emits 2 transition codes per Talk: [Cmd(0x37), Opt(0x3A)], then [O(0x1F), F(0x03)].
        let mut out = Vec::new();
        assert!(kbd.talk(0, &mut out));
        assert_eq!(out, vec![0x37, 0x3A]);
        out.clear();
        assert!(kbd.talk(0, &mut out));
        assert_eq!(out, vec![0x1F, 0x03]);
        assert!(!kbd.talk(0, &mut out));

        // Switch to Handler 3 for distinct Right Shift (0x7B) and update Caps Lock LED.
        kbd.listen(3, &[0x02, HANDLER_EXTENDED]);
        kbd.listen(2, &[0xFF, 0x05]); // Caps Lock LED on (bit 1 = 0)
        assert_eq!(kbd.leds(), 0x05);

        kbd.inject_input(HostInputEvent::Key {
            key: HostKey::RightShift,
            pressed: true,
        });
        out.clear();
        assert!(kbd.talk(0, &mut out));
        assert_eq!(out, vec![0x7B, 0xFF]);
    }
}
