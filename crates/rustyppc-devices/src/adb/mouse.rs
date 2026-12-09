//! Apple Standard `ADB` Mouse (`ADB` default address `$03`, `GMFH2 Table 8-4`).

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::adb::{AdbDevice, default_addr, encode_register_3, special_handler};
use crate::input::{HostInputEvent, MouseButton};

const HANDLER_100CPI: u8 = 0x01;
const HANDLER_200CPI: u8 = 0x02;

/// Single-button Apple Desktop Bus mouse attached to an [`crate::adb::AdbBus`].
pub struct AdbMouse {
    address: u8,
    handler_id: u8,
    srq_enabled: bool,
    collided: bool,
    button_down: bool,
    button_dirty: bool,
    pending_dx: i32,
    pending_dy: i32,
}

impl Default for AdbMouse {
    fn default() -> Self {
        Self::new()
    }
}

impl AdbMouse {
    pub fn new() -> Self {
        Self {
            address: default_addr::MOUSE,
            handler_id: HANDLER_100CPI,
            srq_enabled: true,
            collided: false,
            button_down: false,
            button_dirty: false,
            pending_dx: 0,
            pending_dy: 0,
        }
    }
}

impl AdbDevice for AdbMouse {
    fn default_address(&self) -> u8 {
        default_addr::MOUSE
    }

    fn address(&self) -> u8 {
        self.address
    }

    fn srq_enabled(&self) -> bool {
        self.srq_enabled
    }

    fn has_pending_data(&self) -> bool {
        self.button_dirty || self.pending_dx != 0 || self.pending_dy != 0
    }

    fn set_collision(&mut self, collided: bool) {
        self.collided = collided;
    }

    fn reset(&mut self) {
        self.address = default_addr::MOUSE;
        self.handler_id = HANDLER_100CPI;
        self.srq_enabled = true;
        self.collided = false;
        self.button_dirty = false;
        self.pending_dx = 0;
        self.pending_dy = 0;
    }

    fn flush(&mut self) {
        self.button_dirty = false;
        self.pending_dx = 0;
        self.pending_dy = 0;
    }

    fn talk(&mut self, reg: u8, out: &mut Vec<u8>) -> bool {
        match reg {
            0 => {
                if !self.has_pending_data() {
                    return false;
                }
                // Clamp each poll into 7-bit two's complement (-64..=63), keeping overflow for
                // subsequent polls so fast host pointer movements never lose motion deltas.
                let dx = self.pending_dx.clamp(-64, 63);
                let dy = self.pending_dy.clamp(-64, 63);
                self.pending_dx -= dx;
                self.pending_dy -= dy;
                self.button_dirty = false;

                // `GMFH2 Table 8-4`:
                // Byte 0: bit 7 = button status (0 = down, 1 = up), bits 6:0 = 7-bit signed Y.
                // Byte 1: bit 7 = 1 (unused), bits 6:0 = 7-bit signed X.
                let b0 = (u8::from(!self.button_down) << 7) | ((dy as i8 as u8) & 0x7F);
                let b1 = 0x80 | ((dx as i8 as u8) & 0x7F);
                out.extend_from_slice(&[b0, b1]);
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
        if reg == 3 && data.len() >= 2 {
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
                HANDLER_100CPI | HANDLER_200CPI => {
                    self.handler_id = handler;
                }
                _ => {}
            }
        }
    }

    fn inject_input(&mut self, event: HostInputEvent) -> bool {
        match event {
            HostInputEvent::MouseMove { dx, dy } => {
                if dx == 0 && dy == 0 {
                    return false;
                }
                self.pending_dx = self.pending_dx.saturating_add(i32::from(dx));
                self.pending_dy = self.pending_dy.saturating_add(i32::from(dy));
                true
            }
            HostInputEvent::MouseButton {
                button: MouseButton::Left,
                pressed,
            } if self.button_down != pressed => {
                self.button_down = pressed;
                self.button_dirty = true;
                true
            }
            _ => false,
        }
    }
}

impl Snapshotable for AdbMouse {
    fn snapshot_id(&self) -> &'static str {
        "adb.mouse"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.address)?;
        writer.write_u8(self.handler_id)?;
        writer.write_bool(self.srq_enabled)?;
        writer.write_bool(self.collided)?;
        writer.write_bool(self.button_down)?;
        writer.write_bool(self.button_dirty)?;
        writer.write_i64(i64::from(self.pending_dx))?;
        writer.write_i64(i64::from(self.pending_dy))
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
        self.button_down = reader.read_bool()?;
        self.button_dirty = reader.read_bool()?;
        self.pending_dx = reader.read_i64()? as i32;
        self.pending_dy = reader.read_i64()? as i32;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mouse_splits_large_deltas_across_polls_and_encodes_button_bit() {
        let mut mouse = AdbMouse::new();
        assert!(mouse.inject_input(HostInputEvent::MouseButton {
            button: MouseButton::Left,
            pressed: true,
        }));
        assert!(mouse.inject_input(HostInputEvent::MouseMove { dx: 80, dy: -70 }));

        // First poll clamps to dx=+63 (0x3F), dy=-64 (0x40), button down (bit 7 = 0).
        let mut out = Vec::new();
        assert!(mouse.talk(0, &mut out));
        assert_eq!(out, vec![0x40, 0xBF]);

        // Second poll delivers remaining dx=+17 (0x11), dy=-6 (0x7A), button still down (0).
        out.clear();
        assert!(mouse.talk(0, &mut out));
        assert_eq!(out, vec![0x7A, 0x91]);
        assert!(!mouse.talk(0, &mut out));
    }
}
