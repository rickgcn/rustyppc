//! Apple Desktop Bus (`ADB`) protocol and multi-device bus fabric (`GMFH2 Chapter 8`).
//!
//! Models single-master `ADB` transactions (`SendReset`, `Flush`, `Listen`, `Talk` on registers
//! `0..=3`), `Register 3` handler ID / address relocation (`$00`, `$FD`, `$FE`, `$FF`),
//! deterministic collision resolution during startup enumeration, and autopoll scheduling helpers
//! shared by Apple `Cuda` and future `PMU` controllers.
//!
//! # Unimplemented Hardware Scope
//!
//! - **Bit-level `ADB.DATA` electrical timing**: Transactions complete synchronously within the
//!   host controller packet without simulating microsecond attention/sync pulses.
//! - **Activator-based relocation (`$FD`)**: No simulated physical activator button is modeled;
//!   `$FD` relocation requests are ignored.

pub mod keyboard;
pub mod mouse;

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::input::HostInputEvent;

/// Standard `ADB` default 4-bit device addresses (`GMFH2 Table 8-16`).
pub mod default_addr {
    pub const KEYBOARD: u8 = 0x02;
    pub const MOUSE: u8 = 0x03;
}

/// Reserved `Listen Register 3` special Device Handler IDs (`GMFH2 Table 8-17`).
pub mod special_handler {
    pub const CHANGE_ADDR_AND_SRQ: u8 = 0x00;
    pub const CHANGE_ADDR_IF_ACTIVATOR: u8 = 0xFD;
    pub const CHANGE_ADDR_NO_COLLISION: u8 = 0xFE;
    pub const SELF_TEST: u8 = 0xFF;
}

/// Decoded `ADB` 8-bit command byte (`GMFH2 p.354`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdbCommand {
    SendReset,
    Flush { addr: u8 },
    Listen { addr: u8, reg: u8 },
    Talk { addr: u8, reg: u8 },
    Reserved,
}

impl AdbCommand {
    pub fn decode(byte: u8) -> Self {
        let addr = (byte >> 4) & 0x0F;
        match (byte >> 2) & 0x03 {
            0b00 => match byte & 0x03 {
                0b00 => Self::SendReset,
                0b01 => Self::Flush { addr },
                _ => Self::Reserved,
            },
            0b10 => Self::Listen {
                addr,
                reg: byte & 0x03,
            },
            0b11 => Self::Talk {
                addr,
                reg: byte & 0x03,
            },
            _ => Self::Reserved,
        }
    }

    pub fn encode_talk(addr: u8, reg: u8) -> u8 {
        ((addr & 0x0F) << 4) | 0x0C | (reg & 0x03)
    }

    pub fn encode_listen(addr: u8, reg: u8) -> u8 {
        ((addr & 0x0F) << 4) | 0x08 | (reg & 0x03)
    }

    pub fn encode_flush(addr: u8) -> u8 {
        ((addr & 0x0F) << 4) | 0x01
    }
}

/// Peripheral device attached to an [`AdbBus`].
pub trait AdbDevice: Send + Snapshotable {
    /// Returns the device's power-on default 4-bit `ADB` address (`0..=15`).
    fn default_address(&self) -> u8;

    /// Returns the device's current assigned 4-bit `ADB` address (`0..=15`).
    fn address(&self) -> u8;

    /// Returns `true` if `Service Request` (`SRQ`) is enabled in `Register 3` bit 13.
    fn srq_enabled(&self) -> bool;

    /// Returns `true` when `Talk Register 0` has pending input data to report.
    fn has_pending_data(&self) -> bool;

    /// Marks or clears this device's internal bus-collision flag (`GMFH2 p.364`).
    fn set_collision(&mut self, collided: bool);

    /// Resets the device to its default address, default handler ID, and cleared input queues.
    fn reset(&mut self);

    /// Flushes queued input data without altering address or handler configuration.
    fn flush(&mut self);

    /// Handles `Talk` on register `reg` (`0..=3`), appending payload bytes to `out` on response.
    ///
    /// Returning `false` represents an `ADB` bus timeout (no data available).
    fn talk(&mut self, reg: u8, out: &mut Vec<u8>) -> bool;

    /// Handles `Listen` on register `reg` (`0..=3`) with host-supplied payload `data`.
    fn listen(&mut self, reg: u8, data: &[u8]);

    /// Delivers a bus-agnostic host input event; returns `true` if the device queued new data.
    fn inject_input(&mut self, event: HostInputEvent) -> bool;
}

/// Single-master Apple Desktop Bus fabric managing attached [`AdbDevice`] peripherals.
#[derive(Default)]
pub struct AdbBus {
    devices: Vec<Box<dyn AdbDevice>>,
    last_polled_idx: usize,
}

impl AdbBus {
    pub fn new() -> Self {
        Self::default()
    }

    /// Attaches an `ADB` peripheral device to the bus.
    pub fn attach(&mut self, device: Box<dyn AdbDevice>) {
        self.devices.push(device);
    }

    pub fn len(&self) -> usize {
        self.devices.len()
    }

    pub fn is_empty(&self) -> bool {
        self.devices.is_empty()
    }

    /// Resets all attached `ADB` devices (`SendReset`).
    pub fn reset(&mut self) {
        for dev in &mut self.devices {
            dev.reset();
        }
        self.last_polled_idx = 0;
    }

    /// Broadcasts a host input event to all attached devices; returns `true` if any device now
    /// has pending data ready for polling.
    pub fn inject_input(&mut self, event: HostInputEvent) -> bool {
        let mut queued = false;
        for dev in &mut self.devices {
            if dev.inject_input(event) {
                queued = true;
            }
        }
        queued
    }

    /// Returns `true` if any device matching `device_mask` (or any device when `device_mask == 0`)
    /// has pending `Register 0` data.
    pub fn has_pending_data(&self, device_mask: u16) -> bool {
        self.devices.iter().any(|dev| {
            let addr_bit = 1u16 << (dev.address() & 0x0F);
            let allowed = device_mask == 0 || (device_mask & addr_bit) != 0;
            allowed && dev.srq_enabled() && dev.has_pending_data()
        })
    }

    /// Executes one host `ADB` command byte (with optional `Listen` payload `data`).
    ///
    /// Returns `Some(reply)` when a `Talk` command produces data, or `None` on timeout / non-data
    /// commands (`SendReset`, `Flush`, `Listen`).
    pub fn execute(&mut self, cmd_byte: u8, data: &[u8]) -> Option<Vec<u8>> {
        match AdbCommand::decode(cmd_byte) {
            AdbCommand::SendReset => {
                self.reset();
                None
            }
            AdbCommand::Flush { addr } => {
                for dev in &mut self.devices {
                    if dev.address() == addr {
                        dev.flush();
                    }
                }
                None
            }
            AdbCommand::Listen { addr, reg } => {
                for dev in &mut self.devices {
                    if dev.address() == addr {
                        dev.listen(reg, data);
                    }
                }
                None
            }
            AdbCommand::Talk { addr, reg } => {
                // Collect indices of all devices currently sharing `addr` to model deterministic
                // collision resolution (`GMFH2 p.364`): first responder wins, remaining devices
                // latch collision so subsequent `Listen Reg 3 ($FE)` relocates only the winner.
                let matching: Vec<usize> = self
                    .devices
                    .iter()
                    .enumerate()
                    .filter(|(_, d)| d.address() == addr)
                    .map(|(i, _)| i)
                    .collect();

                if matching.is_empty() {
                    return None;
                }

                let mut out = Vec::with_capacity(8);
                let mut winner: Option<usize> = None;
                for &idx in &matching {
                    out.clear();
                    if self.devices[idx].talk(reg, &mut out) {
                        winner = Some(idx);
                        break;
                    }
                }

                let winner_idx = winner?;
                for &idx in &matching {
                    self.devices[idx].set_collision(idx != winner_idx);
                }
                Some(out)
            }
            AdbCommand::Reserved => None,
        }
    }

    /// Polls the next device with pending `Register 0` data matching `device_mask` (all devices
    /// when `device_mask == 0`), returning `(adb_talk_reg0_cmd, reply_bytes)`.
    pub fn autopoll_next(&mut self, device_mask: u16) -> Option<(u8, Vec<u8>)> {
        let count = self.devices.len();
        if count == 0 {
            return None;
        }
        let mut out = Vec::with_capacity(8);
        for offset in 0..count {
            let idx = (self.last_polled_idx + offset) % count;
            let dev = &mut self.devices[idx];
            let addr = dev.address() & 0x0F;
            let allowed = device_mask == 0 || (device_mask & (1u16 << addr)) != 0;
            if !allowed || !dev.srq_enabled() || !dev.has_pending_data() {
                continue;
            }
            out.clear();
            if dev.talk(0, &mut out) {
                self.last_polled_idx = (idx + 1) % count;
                return Some((AdbCommand::encode_talk(addr, 0), out));
            }
        }
        None
    }
}

impl Snapshotable for AdbBus {
    fn snapshot_id(&self) -> &'static str {
        "adb.bus"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.last_polled_idx as u32)?;
        writer.write_u32(self.devices.len() as u32)?;
        for dev in &self.devices {
            writer.write_bytes(dev.snapshot_id().as_bytes())?;
            writer.write_u32(dev.snapshot_version())?;
            dev.save_state(writer)?;
        }
        Ok(())
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        let last_polled = reader.read_u32()? as usize;
        let count = reader.read_u32()? as usize;
        if count != self.devices.len() {
            return Err(SnapshotError::CorruptData("adb bus device count mismatch"));
        }
        self.last_polled_idx = if count == 0 { 0 } else { last_polled % count };
        for dev in &mut self.devices {
            let id = reader.read_bytes()?;
            let dev_ver = reader.read_u32()?;
            if dev.snapshot_id().as_bytes() != id.as_slice() {
                return Err(SnapshotError::CorruptData(
                    "adb device snapshot_id mismatch",
                ));
            }
            dev.load_state(dev_ver, reader)?;
        }
        Ok(())
    }
}

/// Encodes `Register 3` response word (`GMFH2 Table 8-15`).
pub(crate) fn encode_register_3(
    random_addr_nibble: u8,
    srq_enabled: bool,
    exceptional_event_inactive: bool,
    handler_id: u8,
) -> [u8; 2] {
    let hi = (u8::from(exceptional_event_inactive) << 6)
        | (u8::from(srq_enabled) << 5)
        | (random_addr_nibble & 0x0F);
    [hi, handler_id]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::adb::keyboard::AdbKeyboard;
    use crate::adb::mouse::AdbMouse;
    use crate::input::HostKey;

    #[test]
    fn bus_enumerates_relocates_on_collision_and_autopolls_devices() {
        let mut bus = AdbBus::new();
        bus.attach(Box::new(AdbKeyboard::new()));
        bus.attach(Box::new(AdbKeyboard::new())); // Deliberate address-2 collision
        bus.attach(Box::new(AdbMouse::new()));

        // Talk Reg 3 on addr 2 succeeds; second keyboard latches collision.
        let r3 = bus
            .execute(AdbCommand::encode_talk(2, 3), &[])
            .expect("kbd reg3");
        assert_eq!(r3[1], 0x02);

        // Listen Reg 3 with $FE moves only the non-colliding winner to addr 8.
        bus.execute(AdbCommand::encode_listen(2, 3), &[0x08, 0xFE]);

        // Both addr 8 and addr 2 now respond cleanly.
        assert!(bus.execute(AdbCommand::encode_talk(8, 3), &[]).is_some());
        assert!(bus.execute(AdbCommand::encode_talk(2, 3), &[]).is_some());

        // Mouse responds at default addr 3 with handler 0x01.
        let mr3 = bus
            .execute(AdbCommand::encode_talk(3, 3), &[])
            .expect("mouse reg3");
        assert_eq!(mr3[1], 0x01);

        // SendReset restores all devices back to default addresses.
        bus.execute(0x00, &[]);
        assert!(bus.execute(AdbCommand::encode_talk(8, 3), &[]).is_none());

        // Inject key press and mouse move, verify autopoll drains both.
        let mut single_bus = AdbBus::new();
        single_bus.attach(Box::new(AdbKeyboard::new()));
        single_bus.attach(Box::new(AdbMouse::new()));
        assert!(single_bus.inject_input(HostInputEvent::Key {
            key: HostKey::F,
            pressed: true,
        }));
        assert!(single_bus.inject_input(HostInputEvent::MouseMove { dx: 5, dy: -3 }));

        let (cmd1, data1) = single_bus.autopoll_next(0).expect("kbd autopoll");
        assert_eq!(cmd1, AdbCommand::encode_talk(2, 0));
        assert_eq!(data1, vec![0x03, 0xFF]); // F key-down (0x03)

        let (cmd2, data2) = single_bus.autopoll_next(0).expect("mouse autopoll");
        assert_eq!(cmd2, AdbCommand::encode_talk(3, 0));
        assert_eq!(data2, vec![0xFD, 0x85]); // button up (1), dy=-3 (0x7D), dx=+5 (0x05)
        assert!(single_bus.autopoll_next(0).is_none());
    }
}
