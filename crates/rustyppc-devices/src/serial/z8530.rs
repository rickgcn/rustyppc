//! Zilog `Z85C30` ESCC / SCC dual-channel serial controller (`Z8530UM`, `G3DEVNOTE §2`).
//!
//! Models asynchronous character I/O, standard `Z8530` registers (`WR0..WR15`, `RR0..RR15`),
//! `WR0` Point High / interrupt-reset commands, `WR9` channel and hardware resets, `RR2`
//! status-modified vectors, `RR3` pending flags, per-channel [`IrqSink`] assertion, and `ESCC`
//! enhancements (`WR7'` via `WR15[0]`, extended register readback via `WR7'[6]`, 8-byte receive
//! FIFO, and `WR14[4]` local loopback). Address stride decoding is left to the enclosing chip
//! (such as Apple Heathrow) so this core remains board-independent.
//!
//! # Unimplemented Hardware Scope
//!
//! This behavioral model targets polled and interrupt-driven asynchronous console / serial traffic
//! and intentionally omits the following `Z85C30` / `ESCC` features:
//!
//! - **Synchronous, `SDLC`, `HDLC`, and `LocalTalk` modes**: `CRC` generators/checkers (`WR0`
//!   bits 7:6), `SDLC` status/byte-count FIFO (`RR6`/`RR7` via `WR15[2]`), `WR7'` auto-flag /
//!   auto-EOM / auto-`RTS` bits, and `WR10` sync, loop, `FM`, and `NRZI` encoding.
//! - **Transmit FIFO and programmable baud-rate generator**: The `ESCC` 4-byte transmit FIFO
//!   (`WR7'[5]`), `WR12`/`WR13` baud-rate divider timing (stored and read back without computing
//!   variable bit rates), and `DPLL` (`WR14` bits 7:5) are bypassed; [`Z8530::write_data`]
//!   forwards bytes synchronously to [`SerialBackend`] while `RR0[2]` (`Tx Buffer Empty`) and
//!   `RR1[0]` (`All Sent`) stay set. Host-to-guest receive bytes are paced at a nominal 38,400 bps
//!   character interval when virtual time advances so firmware polled `read-ahead` queues do not
//!   overflow on multi-line pastes.
//! - **Modem control and external/status edge tracking**: `DCD` (`RR0[3]`) and `CTS` (`RR0[5]`)
//!   remain asserted; `Sync/Hunt`, `Break/Abort`, `WR15` external-status interrupt latching, and
//!   `WR5` `DTR`/`RTS` output pins are not modeled.
//! - **`DMA` / Wait-Request and interrupt daisy-chain (`IUS`)**: `WR1` `W/REQ` / `DMA` handshakes,
//!   `WR0` Reset Highest `IUS` (`0b111`), Send Abort (`0b011`), Enable Int on Next Rx Char
//!   (`0b100`), `IEI`/`IEO` daisy-chaining, and `WR9` `NV` / `DLC` bits are not implemented.
//! - **Framing, parity, and character-width masking**: `WR3`/`WR4`/`WR5` bit-length, stop-bit, and
//!   parity checks are not enforced; only receive FIFO overrun (`RR1[5]`) is latched and cleared
//!   via `WR0` Error Reset.

use std::collections::VecDeque;
use std::sync::Arc;

use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::serial::{NullSerial, SerialBackend};

const RX_FIFO_CAPACITY: usize = 8;

/// Nominal 38,400 bps 8N1 character arrival interval (`10 bits / 38,400 bps ≈ 260.4 µs`).
///
/// Prevents instantaneous host paste bursts from overrunning small firmware software `read-ahead`
/// rings (such as Open Firmware's 15-byte SCC queue) while keeping single-keystroke latency zero.
const RX_BYTE_INTERVAL_NS: u64 = 260_417;

// WR1 bits (`Z8530UM §5.2.2`)
const WR1_EXT_INT_EN: u8 = 1 << 0;
const WR1_TX_INT_EN: u8 = 1 << 1;
const WR1_RX_INT_MODE_MASK: u8 = 0x18;

// WR5 bits (`Z8530UM §5.2.6`)
const WR5_TX_ENABLE: u8 = 1 << 3;

// WR7' bits (`Z8530UM §5.2.9`)
const WR7P_EXTENDED_READ: u8 = 1 << 6;

// WR9 bits (`Z8530UM §5.2.11`)
const WR9_MIE: u8 = 1 << 3;
const WR9_STATUS_HIGH: u8 = 1 << 4;

// WR14 bits (`Z8530UM §5.2.15`)
const WR14_LOCAL_LOOPBACK: u8 = 1 << 4;

// WR15 bits (`Z8530UM §5.2.16`)
const WR15_WR7P_EN: u8 = 1 << 0;

// RR0 bits (`Z8530UM §5.3.1`)
const RR0_RX_AVAIL: u8 = 1 << 0;
const RR0_TX_EMPTY: u8 = 1 << 2;
const RR0_DCD: u8 = 1 << 3;
const RR0_SYNC_HUNT: u8 = 1 << 4;
const RR0_CTS: u8 = 1 << 5;
const RR0_TX_UNDERRUN: u8 = 1 << 6;

// RR1 bits (`Z8530UM §5.3.2`)
const RR1_ALL_SENT: u8 = 1 << 0;
const RR1_RESIDUE_DEFAULT: u8 = 0x06; // bits 3:1 = 0b011 in async mode (`Z8530UM Table 5-12`)
const RR1_RX_OVERRUN: u8 = 1 << 5;

/// Logical channel selector on a dual-channel [`Z8530`] controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Channel {
    A = 0,
    B = 1,
}

struct ChannelState {
    reg_ptr: u8,
    wr: [u8; 16],
    wr7p: u8,
    rx_fifo: VecDeque<u8>,
    rx_overrun: bool,
    rx_ip: bool,
    tx_ip: bool,
    ext_ip: bool,
    next_rx_ready: VirtTime,
    backend: Box<dyn SerialBackend>,
}

impl ChannelState {
    fn new(backend: Box<dyn SerialBackend>) -> Self {
        let mut ch = Self {
            reg_ptr: 0,
            wr: [0; 16],
            wr7p: 0,
            rx_fifo: VecDeque::with_capacity(RX_FIFO_CAPACITY),
            rx_overrun: false,
            rx_ip: false,
            tx_ip: false,
            ext_ip: false,
            next_rx_ready: VirtTime::ZERO,
            backend,
        };
        ch.reset();
        ch
    }

    fn reset(&mut self) {
        self.reg_ptr = 0;
        self.wr = [0; 16];
        self.wr7p = 0;
        self.rx_fifo.clear();
        self.rx_overrun = false;
        self.rx_ip = false;
        self.tx_ip = false;
        self.ext_ip = false;
        self.next_rx_ready = VirtTime::ZERO;
    }

    fn extended_read_enabled(&self) -> bool {
        (self.wr7p & WR7P_EXTENDED_READ) != 0
    }

    fn pull_backend_rx(&mut self, now: VirtTime) {
        if now == VirtTime::ZERO {
            while self.rx_fifo.len() < RX_FIFO_CAPACITY {
                let Some(byte) = self.backend.read_rx() else {
                    break;
                };
                self.push_rx_byte(byte);
            }
            return;
        }
        if self.rx_fifo.len() < RX_FIFO_CAPACITY
            && now >= self.next_rx_ready
            && let Some(byte) = self.backend.read_rx()
        {
            self.push_rx_byte(byte);
            self.next_rx_ready =
                VirtTime::from_nanos(now.as_nanos().saturating_add(RX_BYTE_INTERVAL_NS));
        }
    }

    fn next_rx_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        if now != VirtTime::ZERO
            && self.rx_fifo.len() < RX_FIFO_CAPACITY
            && self.backend.has_rx()
            && now < self.next_rx_ready
        {
            Some(self.next_rx_ready)
        } else {
            None
        }
    }

    fn push_rx_byte(&mut self, byte: u8) {
        if self.rx_fifo.len() < RX_FIFO_CAPACITY {
            self.rx_fifo.push_back(byte);
        } else {
            self.rx_overrun = true;
            let _ = self.rx_fifo.pop_back();
            self.rx_fifo.push_back(byte);
        }
        if (self.wr[1] & WR1_RX_INT_MODE_MASK) != 0 {
            self.rx_ip = true;
        }
    }

    fn read_data(&mut self, now: VirtTime) -> u8 {
        self.pull_backend_rx(now);
        let byte = self.rx_fifo.pop_front().unwrap_or(0);
        self.pull_backend_rx(now);
        if self.rx_fifo.is_empty() {
            self.rx_ip = false;
        }
        byte
    }

    fn write_data(&mut self, byte: u8) {
        if (self.wr[14] & WR14_LOCAL_LOOPBACK) != 0 {
            self.push_rx_byte(byte);
        } else if (self.wr[5] & WR5_TX_ENABLE) != 0 || self.wr[5] == 0 {
            // Early boot firmware occasionally emits polled characters before setting WR5[3];
            // forward to the host backend whenever enabled or still unconfigured.
            self.backend.write_tx(byte);
        }
        if (self.wr[1] & WR1_TX_INT_EN) != 0 {
            self.tx_ip = true;
        }
    }

    fn rr0(&mut self, now: VirtTime) -> u8 {
        self.pull_backend_rx(now);
        let mut status = RR0_TX_EMPTY | RR0_DCD | RR0_CTS | RR0_TX_UNDERRUN;
        // In synchronous / SDLC modes (`WR4[3:2] == 0b00`, non-external sync), an idle receiver
        // stays in Hunt mode (`RR0[4] = 1`, `Z8530UM §5.3.1`) so LocalTalk carrier-sense sees an
        // idle wire rather than waiting forever for an active peer transmission to finish.
        if (self.wr[4] & 0x0C) == 0 && (self.wr[4] & 0x30) != 0x30 {
            status |= RR0_SYNC_HUNT;
        }
        if !self.rx_fifo.is_empty() {
            status |= RR0_RX_AVAIL;
        }
        status
    }

    fn rr1(&self) -> u8 {
        let mut status = RR1_ALL_SENT | RR1_RESIDUE_DEFAULT;
        if self.rx_overrun {
            status |= RR1_RX_OVERRUN;
        }
        status
    }

    fn has_active_irq(&self) -> bool {
        let rx_en = (self.wr[1] & WR1_RX_INT_MODE_MASK) != 0;
        let tx_en = (self.wr[1] & WR1_TX_INT_EN) != 0;
        let ext_en = (self.wr[1] & WR1_EXT_INT_EN) != 0;
        (self.rx_ip && rx_en) || (self.tx_ip && tx_en) || (self.ext_ip && ext_en)
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.reg_ptr)?;
        writer.write_bytes(&self.wr)?;
        writer.write_u8(self.wr7p)?;
        let fifo: Vec<u8> = self.rx_fifo.iter().copied().collect();
        writer.write_bytes(&fifo)?;
        writer.write_bool(self.rx_overrun)?;
        writer.write_bool(self.rx_ip)?;
        writer.write_bool(self.tx_ip)?;
        writer.write_bool(self.ext_ip)
    }

    fn load_state(&mut self, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.reg_ptr = reader.read_u8()? & 0x0F;
        let wr = reader.read_bytes()?;
        if wr.len() != 16 {
            return Err(SnapshotError::CorruptData(
                "z8530 wr array must be 16 bytes",
            ));
        }
        self.wr.copy_from_slice(&wr);
        self.wr7p = reader.read_u8()?;
        let fifo = reader.read_bytes()?;
        self.rx_fifo.clear();
        for b in fifo.into_iter().take(RX_FIFO_CAPACITY) {
            self.rx_fifo.push_back(b);
        }
        self.rx_overrun = reader.read_bool()?;
        self.rx_ip = reader.read_bool()?;
        self.tx_ip = reader.read_bool()?;
        self.ext_ip = reader.read_bool()?;
        self.next_rx_ready = VirtTime::ZERO;
        Ok(())
    }
}

/// Dual-channel Zilog `Z85C30` ESCC serial controller.
pub struct Z8530 {
    channels: [ChannelState; 2],
    /// Shared interrupt vector base (`WR2`, `Z8530UM §5.2.3`).
    wr2: u8,
    /// Shared Master Interrupt Control register (`WR9`, `Z8530UM §5.2.11`).
    wr9: u8,
    irq_sink: Option<Arc<dyn IrqSink>>,
    irq_a: IrqId,
    irq_b: IrqId,
    now: VirtTime,
    trace: Arc<dyn TraceSink>,
}

impl Z8530 {
    pub fn new(
        backend_a: Box<dyn SerialBackend>,
        backend_b: Box<dyn SerialBackend>,
        irq_sink: Option<Arc<dyn IrqSink>>,
        irq_a: IrqId,
        irq_b: IrqId,
    ) -> Self {
        Self {
            channels: [ChannelState::new(backend_a), ChannelState::new(backend_b)],
            wr2: 0,
            wr9: 0,
            irq_sink,
            irq_a,
            irq_b,
            now: VirtTime::ZERO,
            trace: Arc::new(NullTrace),
        }
    }

    pub fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        self.trace = trace;
    }

    pub fn set_now(&mut self, now: VirtTime) {
        self.now = now;
    }

    pub fn new_null() -> Self {
        Self::new(
            Box::new(NullSerial),
            Box::new(NullSerial),
            None,
            IrqId(15),
            IrqId(16),
        )
    }

    pub fn reset(&mut self) {
        self.channels[0].reset();
        self.channels[1].reset();
        self.wr2 = 0;
        self.wr9 = 0;
        self.update_irqs();
    }

    /// Polls both host backends for newly arrived input bytes and updates interrupt lines.
    pub fn poll_rx(&mut self) {
        let now = self.now;
        self.channels[0].pull_backend_rx(now);
        self.channels[1].pull_backend_rx(now);
        self.update_irqs();
    }

    /// Returns the earliest virtual time when the next queued host RX byte will arrive on wire.
    pub fn next_rx_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        match (
            self.channels[0].next_rx_deadline(now),
            self.channels[1].next_rx_deadline(now),
        ) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
    }

    /// Reads the control/status port for `channel`, auto-resetting `reg_ptr` to `0` (`Z8530UM §5.3`).
    pub fn read_control(&mut self, channel: Channel) -> u8 {
        let idx = channel as usize;
        let reg = self.channels[idx].reg_ptr;
        let now = self.now;
        self.channels[idx].reg_ptr = 0;

        match reg {
            0 => self.channels[idx].rr0(now),
            1 => self.channels[idx].rr1(),
            2 => match channel {
                Channel::A => self.wr2,
                Channel::B => self.modified_vector(),
            },
            3 => match channel {
                Channel::A => self.rr3(),
                Channel::B => 0,
            },
            4 => {
                if self.channels[idx].extended_read_enabled() {
                    self.channels[idx].wr[4]
                } else {
                    self.channels[idx].rr0(now)
                }
            }
            5 => {
                if self.channels[idx].extended_read_enabled() {
                    self.channels[idx].wr[5]
                } else {
                    self.channels[idx].rr1()
                }
            }
            6 => self.wr2,
            7 => self.rr3(),
            8 => {
                let b = self.channels[idx].read_data(now);
                self.update_irqs();
                b
            }
            9 => {
                if self.channels[idx].extended_read_enabled() {
                    self.channels[idx].wr[3]
                } else {
                    self.channels[idx].wr[13]
                }
            }
            10 => 0,
            11 => {
                if self.channels[idx].extended_read_enabled() {
                    self.channels[idx].wr[10]
                } else {
                    0
                }
            }
            12 => self.channels[idx].wr[12],
            13 => self.channels[idx].wr[13],
            14 => {
                if self.channels[idx].extended_read_enabled() {
                    self.channels[idx].wr7p
                } else {
                    0
                }
            }
            15 => self.channels[idx].wr[15],
            _ => 0,
        }
    }

    /// Writes the control/command port for `channel` (`Z8530UM §5.2`).
    pub fn write_control(&mut self, channel: Channel, value: u8) {
        let idx = channel as usize;
        let reg = self.channels[idx].reg_ptr;

        if reg == 0 {
            let mut next_ptr = value & 0x07;
            let cmd = (value >> 3) & 0x07;
            match cmd {
                0b001 => next_ptr |= 0x08, // Point High (selects registers 8..=15)
                0b010 => self.channels[idx].ext_ip = false, // Reset Ext/Status Interrupts
                0b101 => self.channels[idx].tx_ip = false, // Reset Tx Int Pending
                0b110 => self.channels[idx].rx_overrun = false, // Error Reset
                _ => {}
            }
            self.channels[idx].reg_ptr = next_ptr;
            self.update_irqs();
            return;
        }

        self.channels[idx].reg_ptr = 0;
        match reg {
            2 => self.wr2 = value,
            7 => {
                if (self.channels[idx].wr[15] & WR15_WR7P_EN) != 0 {
                    self.channels[idx].wr7p = value;
                } else {
                    self.channels[idx].wr[7] = value;
                }
            }
            8 => self.channels[idx].write_data(value),
            9 => {
                let reset_cmd = (value >> 6) & 0x03;
                self.wr9 = value & 0x3F;
                match reset_cmd {
                    0b01 => {
                        self.channels[1].reset();
                        if self
                            .trace
                            .is_enabled(TraceSubsystem::SERIAL, TraceLevel::Info)
                        {
                            self.trace.record(
                                self.now,
                                None,
                                TraceSubsystem::SERIAL,
                                TraceLevel::Info,
                                TraceKind::Text("SCC Channel B reset (WR9)".to_string()),
                            );
                        }
                    }
                    0b10 => {
                        self.channels[0].reset();
                        if self
                            .trace
                            .is_enabled(TraceSubsystem::SERIAL, TraceLevel::Info)
                        {
                            self.trace.record(
                                self.now,
                                None,
                                TraceSubsystem::SERIAL,
                                TraceLevel::Info,
                                TraceKind::Text("SCC Channel A reset (WR9)".to_string()),
                            );
                        }
                    }
                    0b11 => {
                        // Force Hardware Reset preserves MIE / Status High-Low / DLC in this write.
                        self.channels[0].reset();
                        self.channels[1].reset();
                        if self
                            .trace
                            .is_enabled(TraceSubsystem::SERIAL, TraceLevel::Info)
                        {
                            self.trace.record(
                                self.now,
                                None,
                                TraceSubsystem::SERIAL,
                                TraceLevel::Info,
                                TraceKind::Text("SCC force hardware reset (WR9)".to_string()),
                            );
                        }
                    }
                    _ => {}
                }
            }
            r if r < 16 => {
                self.channels[idx].wr[r as usize] = value;
                if matches!(r, 4 | 12 | 13)
                    && self
                        .trace
                        .is_enabled(TraceSubsystem::SERIAL, TraceLevel::Debug)
                {
                    let ch_label = if channel == Channel::A { 'A' } else { 'B' };
                    self.trace.record(
                        self.now,
                        None,
                        TraceSubsystem::SERIAL,
                        TraceLevel::Debug,
                        TraceKind::Text(format!("SCC ch{ch_label} WR{r} <- {value:#04X}")),
                    );
                }
                if r == 1 {
                    self.channels[idx].pull_backend_rx(self.now);
                    if !self.channels[idx].rx_fifo.is_empty() && (value & WR1_RX_INT_MODE_MASK) != 0
                    {
                        self.channels[idx].rx_ip = true;
                    }
                }
            }
            _ => {}
        }
        self.update_irqs();
    }

    pub fn read_data(&mut self, channel: Channel) -> u8 {
        let byte = self.channels[channel as usize].read_data(self.now);
        self.update_irqs();
        if self
            .trace
            .is_enabled(TraceSubsystem::SERIAL, TraceLevel::Trace)
        {
            let ch_label = if channel == Channel::A { 'A' } else { 'B' };
            self.trace.record(
                self.now,
                None,
                TraceSubsystem::SERIAL,
                TraceLevel::Trace,
                TraceKind::Text(format!("SCC ch{ch_label} RX {byte:#04X}")),
            );
        }
        byte
    }

    /// Transmits `value` on `channel`, or routes it into the local RX FIFO when `WR14[4]` is set.
    ///
    /// Forwards bytes to [`SerialBackend`] when `WR5[3]` (`Tx Enable`) is set or when `WR5` is
    /// still `0` (preserving early-boot polled console output before `WR5` initialization).
    pub fn write_data(&mut self, channel: Channel, value: u8) {
        self.channels[channel as usize].write_data(value);
        self.update_irqs();
        if self
            .trace
            .is_enabled(TraceSubsystem::SERIAL, TraceLevel::Trace)
        {
            let ch_label = if channel == Channel::A { 'A' } else { 'B' };
            self.trace.record(
                self.now,
                None,
                TraceSubsystem::SERIAL,
                TraceLevel::Trace,
                TraceKind::Text(format!("SCC ch{ch_label} TX {value:#04X}")),
            );
        }
    }

    fn rr3(&self) -> u8 {
        let a = &self.channels[0];
        let b = &self.channels[1];
        (u8::from(a.rx_ip) << 5)
            | (u8::from(a.tx_ip) << 4)
            | (u8::from(a.ext_ip) << 3)
            | (u8::from(b.rx_ip) << 2)
            | (u8::from(b.tx_ip) << 1)
            | u8::from(b.ext_ip)
    }

    /// Computes Channel B's status-modified interrupt vector (`Z8530UM Table 5-6`).
    fn modified_vector(&self) -> u8 {
        let a = &self.channels[0];
        let b = &self.channels[1];
        let code: u8 = if a.rx_ip {
            0b110
        } else if a.tx_ip {
            0b100
        } else if a.ext_ip {
            0b101
        } else if b.rx_ip {
            0b010
        } else if b.tx_ip {
            0b000
        } else if b.ext_ip {
            0b001
        } else {
            0b011 // No interrupt pending
        };

        if (self.wr9 & WR9_STATUS_HIGH) != 0 {
            let rev = ((code & 1) << 2) | (code & 2) | ((code >> 2) & 1);
            (self.wr2 & !0x70) | (rev << 4)
        } else {
            (self.wr2 & !0x0E) | (code << 1)
        }
    }

    fn update_irqs(&self) {
        let Some(sink) = &self.irq_sink else {
            return;
        };
        let mie = (self.wr9 & WR9_MIE) != 0;
        sink.set_level(self.irq_a, mie && self.channels[0].has_active_irq());
        sink.set_level(self.irq_b, mie && self.channels[1].has_active_irq());
    }
}

impl Snapshotable for Z8530 {
    fn snapshot_id(&self) -> &'static str {
        "serial.z8530"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        self.channels[0].save_state(writer)?;
        self.channels[1].save_state(writer)?;
        writer.write_u8(self.wr2)?;
        writer.write_u8(self.wr9)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.channels[0].load_state(reader)?;
        self.channels[1].load_state(reader)?;
        self.wr2 = reader.read_u8()?;
        self.wr9 = reader.read_u8()?;
        self.update_irqs();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;
    use std::sync::Mutex;

    use super::*;
    use crate::irq::heathrow::{HeathrowIrq, line};
    use rustyppc_core::irq::{CpuId, InterruptController};

    #[derive(Default)]
    struct TestBuffer {
        rx: VecDeque<u8>,
        tx: Vec<u8>,
    }

    struct SharedBuffer(Arc<Mutex<TestBuffer>>);

    impl SerialBackend for SharedBuffer {
        fn write_tx(&mut self, byte: u8) {
            self.0.lock().unwrap().tx.push(byte);
        }
        fn read_rx(&mut self) -> Option<u8> {
            self.0.lock().unwrap().rx.pop_front()
        }
        fn has_rx(&self) -> bool {
            !self.0.lock().unwrap().rx.is_empty()
        }
    }

    #[test]
    fn tx_rx_point_high_escc_extended_read_and_irq_flow() {
        let host_a = Arc::new(Mutex::new(TestBuffer::default()));
        let pic = Arc::new(HeathrowIrq::new());
        let irq_sink: Arc<dyn IrqSink> = pic.clone();

        let mut scc = Z8530::new(
            Box::new(SharedBuffer(Arc::clone(&host_a))),
            Box::new(NullSerial),
            Some(irq_sink),
            line::SCC_A,
            line::SCC_B,
        );

        // Program WR9 (MIE) via Point High (0x08 | 0x01 = 0x09) and WR1 (Rx + Tx Int En).
        scc.write_control(Channel::A, 0x09);
        scc.write_control(Channel::A, WR9_MIE);
        scc.write_control(Channel::A, 0x01);
        scc.write_control(Channel::A, WR1_TX_INT_EN | 0x10);
        // Enable TX (WR5[3]) and write "0 > " to Channel A data port.
        scc.write_control(Channel::A, 0x05);
        scc.write_control(Channel::A, WR5_TX_ENABLE | 0x60);

        for &b in b"0 > " {
            assert_ne!(scc.read_control(Channel::A) & RR0_TX_EMPTY, 0);
            scc.write_data(Channel::A, b);
        }
        assert_eq!(host_a.lock().unwrap().tx, b"0 > ");

        // Verify TX interrupt asserted in RR3 (bit 4) and Heathrow PIC.
        scc.write_control(Channel::A, 0x03);
        assert_eq!(scc.read_control(Channel::A) & (1 << 4), 1 << 4);
        pic.write_reg(0x24, rustyppc_core::endian::AccessSize::U32, 1 << 15)
            .unwrap();
        assert!(pic.is_pending_for(CpuId(0)));

        // Reset Tx Int Pending via WR0 command 0b101 (0x28) lowers SCC_A wire (LEVELS bit 15 -> 0).
        scc.write_control(Channel::A, 0x28);
        assert_eq!(
            pic.read_reg(0x2C, rustyppc_core::endian::AccessSize::U32)
                .unwrap()
                & (1 << 15),
            0
        );
        pic.write_reg(0x28, rustyppc_core::endian::AccessSize::U32, 1 << 15)
            .unwrap();
        assert!(!pic.is_pending_for(CpuId(0)));

        // Feed host RX input and verify RR0[RX_AVAIL], IRQ assertion, and data readback.
        host_a.lock().unwrap().rx.extend(b"ls\r");
        scc.poll_rx();
        assert!(pic.is_pending_for(CpuId(0)));
        assert_ne!(scc.read_control(Channel::A) & RR0_RX_AVAIL, 0);
        assert_eq!(scc.read_data(Channel::A), b'l');
        assert_eq!(scc.read_data(Channel::A), b's');
        assert_eq!(scc.read_data(Channel::A), b'\r');
        assert_eq!(scc.read_control(Channel::A) & RR0_RX_AVAIL, 0);
        assert_eq!(
            pic.read_reg(0x2C, rustyppc_core::endian::AccessSize::U32)
                .unwrap()
                & (1 << 15),
            0
        );
        pic.write_reg(0x28, rustyppc_core::endian::AccessSize::U32, 1 << 15)
            .unwrap();
        assert!(!pic.is_pending_for(CpuId(0)));

        // ESCC WR7' extended read: enable WR15[0], set WR7'[6], write WR4=0x44, read back RR4.
        scc.write_control(Channel::A, 0x0F);
        scc.write_control(Channel::A, WR15_WR7P_EN);
        scc.write_control(Channel::A, 0x07);
        scc.write_control(Channel::A, WR7P_EXTENDED_READ);
        scc.write_control(Channel::A, 0x04);
        scc.write_control(Channel::A, 0x44);
        scc.write_control(Channel::A, 0x04);
        assert_eq!(scc.read_control(Channel::A), 0x44);
    }

    #[test]
    fn local_loopback_routes_tx_into_rx_fifo() {
        let mut scc = Z8530::new_null();
        // Enable WR14[4] Local Loopback via Point High (0x0E).
        scc.write_control(Channel::B, 0x0E);
        scc.write_control(Channel::B, WR14_LOCAL_LOOPBACK);
        scc.write_data(Channel::B, 0xA5);
        assert_ne!(scc.read_control(Channel::B) & RR0_RX_AVAIL, 0);
        assert_eq!(scc.read_data(Channel::B), 0xA5);
    }

    #[test]
    fn rr0_sync_hunt_reflects_idle_synchronous_modes() {
        let mut scc = Z8530::new_null();

        // SDLC mode (`WR4 = 0x20`: stop bits = 00, SDLC sync = 10) reports RR0_SYNC_HUNT.
        scc.write_control(Channel::B, 0x04);
        scc.write_control(Channel::B, 0x20);
        assert_ne!(scc.read_control(Channel::B) & RR0_SYNC_HUNT, 0);

        // Asynchronous mode (`WR4 = 0x44`: 1 stop bit) clears RR0_SYNC_HUNT.
        scc.write_control(Channel::B, 0x04);
        scc.write_control(Channel::B, 0x44);
        assert_eq!(scc.read_control(Channel::B) & RR0_SYNC_HUNT, 0);

        // External sync mode (`WR4 = 0x30`: WR4[5:4] = 0b11) clears RR0_SYNC_HUNT.
        scc.write_control(Channel::B, 0x04);
        scc.write_control(Channel::B, 0x30);
        assert_eq!(scc.read_control(Channel::B) & RR0_SYNC_HUNT, 0);
    }

    #[test]
    fn rx_burst_is_paced_at_character_interval_when_virtual_time_advances() {
        let host_a = Arc::new(Mutex::new(TestBuffer::default()));
        let mut scc = Z8530::new(
            Box::new(SharedBuffer(Arc::clone(&host_a))),
            Box::new(NullSerial),
            None,
            line::SCC_A,
            line::SCC_B,
        );

        let payload = b"hex\r: $D find-device ;\runselect-dev";
        host_a.lock().unwrap().rx.extend(payload);

        let mut now_ns = 1_000_000_000u64;
        let mut received = Vec::new();
        scc.set_now(VirtTime::from_nanos(now_ns));

        // First byte arrives immediately with zero interactive latency.
        assert_ne!(scc.read_control(Channel::A) & RR0_RX_AVAIL, 0);
        received.push(scc.read_data(Channel::A));

        // Immediately afterwards (same timestamp), the next byte is not yet ready on the wire.
        assert_eq!(scc.read_control(Channel::A) & RR0_RX_AVAIL, 0);
        assert_eq!(
            scc.next_rx_deadline(VirtTime::from_nanos(now_ns)),
            Some(VirtTime::from_nanos(now_ns + RX_BYTE_INTERVAL_NS))
        );

        // Advance time step-by-step and verify every byte arrives intact in order.
        while received.len() < payload.len() {
            now_ns += RX_BYTE_INTERVAL_NS;
            scc.set_now(VirtTime::from_nanos(now_ns));
            assert_ne!(scc.read_control(Channel::A) & RR0_RX_AVAIL, 0);
            received.push(scc.read_data(Channel::A));
        }

        assert_eq!(received.as_slice(), payload);
        assert_eq!(scc.read_control(Channel::A) & RR0_RX_AVAIL, 0);
        assert_eq!(scc.next_rx_deadline(VirtTime::from_nanos(now_ns)), None);
    }
}
