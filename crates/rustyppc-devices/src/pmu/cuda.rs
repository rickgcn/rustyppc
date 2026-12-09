//! Apple Cuda (`68HC05`) system-management microcontroller and `ViaCuda` binding
//! (`G3DEVNOTE §2`, `APPLE-VIA`).
//!
//! Cuda connects to Heathrow `VIA1` over three `Port B` handshake lines plus the external-`CB1`
//! shift register (`SR`):
//! - `PB3` (`TREQ#`, input, active-low): Cuda requests host attention or signals more reply bytes.
//! - `PB4` (`TACK`, output): host toggles after every byte transferred.
//! - `PB5` (`TIP#`, output, active-low): host holds low while a packet transfer is active.
//! - `ACR[4]` (`SR` direction): `1` = host to Cuda, `0` = Cuda to host.
//!
//! Byte shifts complete after a deterministic virtual delay ([`CUDA_SR_DELAY_NS`]) via
//! [`Cuda::tick`] and [`Cuda::next_deadline`], preventing re-entrant `SR` interrupts inside the
//! host's `ORB` write instruction while allowing idle fast-forwarding through the scheduler.
//!
//! # Unimplemented Hardware Scope
//!
//! - **1 Hz RTC tick interrupts**: `SET_ONE_SECOND_MODE` (`0x1D`) stores the requested mode for
//!   compatibility, but periodic unsolicited 1-second packets are not emitted.
//! - **ADB device bus and autopoll**: `ADB_PACKET` (`0x00`) currently returns the standard
//!   empty/timeout status (`[0x00, 0x00, cmd]`); keyboard and mouse devices will attach via a
//!   dedicated ADB bus interface later.
//! - **Personality Card `I2C` peripherals**: `GET_SET_IIC` (`0x22`) and `COMBINED_FORMAT_IIC`
//!   (`0x25`) dispatch over an attached [`I2cBus`]; board builders mount `SDRAM` `SPD` `EEPROM`s
//!   and future audio/video `I2C` codecs on that bus, while unpopulated addresses return `NACK`.
//! - **68HC05 internal ROM / timer execution**: `GET_6805_ADDR` (`0x02`) and `SET_6805_ADDR`
//!   (`0x08`) expose only the 256-byte PRAM window and zeroed stub addresses rather than an
//!   emulated `68HC05` MCU core.

use std::sync::Arc;

use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;

use crate::i2c::I2cBus;
use crate::pmu::via6522::{Via6522, reg};
use crate::pmu::{PowerSignal, PowerSink};

/// Deterministic virtual delay (`50 us`) for one 8-bit Cuda shift-register handshake.
pub const CUDA_SR_DELAY_NS: u64 = 50_000;

/// Default RTC start time: `1998-01-01 00:00:00 UTC` in Macintosh epoch seconds (since `1904-01-01`).
pub const DEFAULT_RTC_MAC_SECS: u32 = 2_966_457_600;

const PRAM_SIZE: usize = 256;
const MAX_PACKET_LEN: usize = 64;

// VIA1 Port B handshake bit assignments (`PB3 = TREQ#`, `PB4 = TACK`, `PB5 = TIP#`).
const TREQ_BIT_INDEX: u8 = 3;
const BIT_TACK: u8 = 1 << 4;
const BIT_TIP: u8 = 1 << 5;

// Cuda packet types (byte 0).
const PKT_ADB: u8 = 0x00;
const PKT_CUDA: u8 = 0x01;
const PKT_ERROR: u8 = 0x02;

// Cuda command opcodes within `PKT_CUDA` (byte 1).
const CMD_WARM_START: u8 = 0x00;
const CMD_AUTOPOLL: u8 = 0x01;
const CMD_GET_6805_ADDR: u8 = 0x02;
const CMD_GET_TIME: u8 = 0x03;
const CMD_GET_PRAM: u8 = 0x07;
const CMD_SET_6805_ADDR: u8 = 0x08;
const CMD_SET_TIME: u8 = 0x09;
const CMD_POWERDOWN: u8 = 0x0A;
const CMD_POWERUP_TIME: u8 = 0x0B;
const CMD_SET_PRAM: u8 = 0x0C;
const CMD_MS_RESET: u8 = 0x0D;
const CMD_SEND_DFAC: u8 = 0x0E;
const CMD_RESET_SYSTEM: u8 = 0x11;
const CMD_SET_IPL: u8 = 0x12;
const CMD_FILE_SERVER_FLAG: u8 = 0x13;
const CMD_SET_AUTO_RATE: u8 = 0x14;
const CMD_GET_AUTO_RATE: u8 = 0x16;
const CMD_SET_DEVICE_LIST: u8 = 0x19;
const CMD_GET_DEVICE_LIST: u8 = 0x1A;
const CMD_SET_ONE_SECOND_MODE: u8 = 0x1B;
const CMD_SET_POWER_MESSAGES: u8 = 0x21;
const CMD_GET_SET_IIC: u8 = 0x22;
const CMD_WAKEUP: u8 = 0x23;
const CMD_TIMER_TICKLE: u8 = 0x24;
const CMD_COMBINED_FORMAT_IIC: u8 = 0x25;

// Cuda `PKT_ERROR` status codes.
const ERR_UNKNOWN_PKT: u8 = 0x01;
const ERR_UNKNOWN_CMD: u8 = 0x02;
const ERR_IIC_NACK: u8 = 0x05;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum TransferPhase {
    Idle = 0,
    ReceivingFromHost = 1,
    ResponsePending = 2,
    SendingToHost = 3,
}

impl TransferPhase {
    fn from_u8(val: u8) -> SnapshotResult<Self> {
        match val {
            0 => Ok(Self::Idle),
            1 => Ok(Self::ReceivingFromHost),
            2 => Ok(Self::ResponsePending),
            3 => Ok(Self::SendingToHost),
            _ => Err(SnapshotError::CorruptData("invalid cuda transfer phase")),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum PendingSrAction {
    None = 0,
    ClockHostByte = 1,
    NotifyResponseReady = 2,
    ClockCudaByte = 3,
    NotifyEndOfTransfer = 4,
}

impl PendingSrAction {
    fn from_u8(val: u8) -> SnapshotResult<Self> {
        match val {
            0 => Ok(Self::None),
            1 => Ok(Self::ClockHostByte),
            2 => Ok(Self::NotifyResponseReady),
            3 => Ok(Self::ClockCudaByte),
            4 => Ok(Self::NotifyEndOfTransfer),
            _ => Err(SnapshotError::CorruptData("invalid cuda pending sr action")),
        }
    }
}

/// Apple Cuda protocol engine, deterministic RTC, and 256-byte PRAM.
pub struct Cuda {
    phase: TransferPhase,
    last_tip_low: bool,
    last_tack: bool,
    pending_action: PendingSrAction,
    pending_sr_at: Option<VirtTime>,
    in_buf: Vec<u8>,
    out_buf: Vec<u8>,
    out_idx: usize,
    rtc_base_secs: u32,
    powerup_time: u32,
    pram: [u8; PRAM_SIZE],
    autopoll: bool,
    auto_rate: u8,
    device_list: u16,
    file_server_flag: u8,
    one_second_mode: u8,
    power_messages: u8,
    power_sink: Option<Arc<dyn PowerSink>>,
    i2c_bus: I2cBus,
    /// Active 7-bit `I2C` slave address for an in-flight streaming read (terminated when host
    /// deasserts `TIP#` high).
    i2c_stream_addr7: Option<u8>,
}

impl Cuda {
    pub fn new(initial_rtc_mac_secs: u32, power_sink: Option<Arc<dyn PowerSink>>) -> Self {
        Self::with_i2c_bus(initial_rtc_mac_secs, power_sink, I2cBus::new())
    }

    pub fn with_i2c_bus(
        initial_rtc_mac_secs: u32,
        power_sink: Option<Arc<dyn PowerSink>>,
        i2c_bus: I2cBus,
    ) -> Self {
        Self {
            phase: TransferPhase::Idle,
            last_tip_low: false,
            last_tack: true,
            pending_action: PendingSrAction::None,
            pending_sr_at: None,
            in_buf: Vec::with_capacity(MAX_PACKET_LEN),
            out_buf: Vec::with_capacity(MAX_PACKET_LEN),
            out_idx: 0,
            rtc_base_secs: initial_rtc_mac_secs,
            powerup_time: 0,
            pram: [0; PRAM_SIZE],
            autopoll: false,
            auto_rate: 11,
            device_list: 0,
            file_server_flag: 0,
            one_second_mode: 0,
            power_messages: 0,
            power_sink,
            i2c_bus,
            i2c_stream_addr7: None,
        }
    }

    pub fn i2c_bus(&self) -> &I2cBus {
        &self.i2c_bus
    }

    pub fn i2c_bus_mut(&mut self) -> &mut I2cBus {
        &mut self.i2c_bus
    }

    /// Resets transient wire protocol state while preserving battery-backed PRAM and RTC base.
    pub fn reset(&mut self, via: &mut Via6522) {
        self.phase = TransferPhase::Idle;
        self.last_tip_low = false;
        self.last_tack = true;
        self.pending_action = PendingSrAction::None;
        self.pending_sr_at = None;
        self.in_buf.clear();
        self.out_buf.clear();
        self.out_idx = 0;
        self.autopoll = false;
        self.i2c_stream_addr7 = None;
        self.i2c_bus.reset();
        via.set_input_b_bit(TREQ_BIT_INDEX, true);
    }

    pub fn pram(&self) -> &[u8; PRAM_SIZE] {
        &self.pram
    }

    pub fn pram_mut(&mut self) -> &mut [u8; PRAM_SIZE] {
        &mut self.pram
    }

    /// Returns the deterministic Macintosh-epoch RTC timestamp (seconds since `1904-01-01`).
    pub fn current_rtc_secs(&self, now: VirtTime) -> u32 {
        let elapsed_secs = (now.as_nanos() / 1_000_000_000) as u32;
        self.rtc_base_secs.wrapping_add(elapsed_secs)
    }

    pub fn next_deadline(&self) -> Option<VirtTime> {
        self.pending_sr_at
    }

    /// Evaluates `VIA1` `Port B` and `ACR` changes after a register write and schedules any
    /// resulting Cuda shift-register handshake.
    pub fn sync_with_via(&mut self, via: &mut Via6522, now: VirtTime) {
        let pins = via.port_b_pins();
        let tip_low = (pins & BIT_TIP) == 0;
        let tack = (pins & BIT_TACK) != 0;
        let sr_out = via.sr_direction_out();

        if !self.last_tip_low && tip_low {
            // TIP# asserted (1 -> 0): start of packet transfer.
            if sr_out {
                if !self.out_buf.is_empty() {
                    // Collision: Cuda already has a response pending; hold TREQ# low and re-signal.
                    via.set_input_b_bit(TREQ_BIT_INDEX, false);
                    self.phase = TransferPhase::ResponsePending;
                    self.schedule(PendingSrAction::NotifyResponseReady, now);
                } else {
                    self.in_buf.clear();
                    self.phase = TransferPhase::ReceivingFromHost;
                    self.schedule(PendingSrAction::ClockHostByte, now);
                }
            } else if !self.out_buf.is_empty() {
                self.phase = TransferPhase::SendingToHost;
                self.schedule(PendingSrAction::ClockCudaByte, now);
            } else {
                via.set_input_b_bit(TREQ_BIT_INDEX, true);
                self.phase = TransferPhase::Idle;
                self.schedule(PendingSrAction::NotifyEndOfTransfer, now);
            }
        } else if self.last_tip_low && tip_low && tack != self.last_tack {
            // TIP# held low and TACK toggled: clock next byte in active direction.
            match self.phase {
                TransferPhase::ReceivingFromHost => {
                    self.schedule(PendingSrAction::ClockHostByte, now);
                }
                TransferPhase::SendingToHost => {
                    if self.out_idx < self.out_buf.len() || self.i2c_stream_addr7.is_some() {
                        self.schedule(PendingSrAction::ClockCudaByte, now);
                    } else {
                        via.set_input_b_bit(TREQ_BIT_INDEX, true);
                        self.schedule(PendingSrAction::NotifyEndOfTransfer, now);
                    }
                }
                TransferPhase::Idle | TransferPhase::ResponsePending => {}
            }
        } else if self.last_tip_low && !tip_low {
            // TIP# deasserted (0 -> 1): end of packet transfer.
            match self.phase {
                TransferPhase::ReceivingFromHost => {
                    if self.pending_action == PendingSrAction::ClockHostByte {
                        self.push_in_byte(via.sr_value());
                        self.clear_schedule();
                    }
                    self.execute_packet(now);
                    if !self.out_buf.is_empty() {
                        via.set_input_b_bit(TREQ_BIT_INDEX, false);
                        self.phase = TransferPhase::ResponsePending;
                        self.schedule(PendingSrAction::NotifyResponseReady, now);
                    } else {
                        via.set_input_b_bit(TREQ_BIT_INDEX, true);
                        self.phase = TransferPhase::Idle;
                        self.schedule(PendingSrAction::NotifyEndOfTransfer, now);
                    }
                }
                TransferPhase::SendingToHost => {
                    self.i2c_stream_addr7 = None;
                    self.out_buf.clear();
                    self.out_idx = 0;
                    via.set_input_b_bit(TREQ_BIT_INDEX, true);
                    self.phase = TransferPhase::Idle;
                    self.schedule(PendingSrAction::NotifyEndOfTransfer, now);
                }
                TransferPhase::ResponsePending => {
                    via.set_input_b_bit(TREQ_BIT_INDEX, false);
                    self.schedule(PendingSrAction::NotifyResponseReady, now);
                }
                TransferPhase::Idle => {
                    via.set_input_b_bit(TREQ_BIT_INDEX, true);
                    self.schedule(PendingSrAction::NotifyEndOfTransfer, now);
                }
            }
        } else if !tip_low && tack != self.last_tack && self.phase == TransferPhase::Idle {
            // Host toggled TACK while TIP# is deasserted (Cuda idle sync handshake):
            // TACK 1->0 pulls TREQ# low and clocks an SR completion; TACK 0->1 releases TREQ# high
            // and clocks the closing SR completion.
            if !tack {
                via.set_input_b_bit(TREQ_BIT_INDEX, false);
                self.schedule(PendingSrAction::NotifyResponseReady, now);
            } else {
                via.set_input_b_bit(TREQ_BIT_INDEX, true);
                self.schedule(PendingSrAction::NotifyEndOfTransfer, now);
            }
        }

        self.last_tip_low = tip_low;
        self.last_tack = tack;
    }

    /// Fires any pending Cuda shift-register completion whose deadline is at or before `now`.
    pub fn tick(&mut self, via: &mut Via6522, now: VirtTime) {
        let Some(deadline) = self.pending_sr_at else {
            return;
        };
        if now < deadline {
            return;
        }
        let action = self.pending_action;
        self.clear_schedule();

        match action {
            PendingSrAction::None => {}
            PendingSrAction::ClockHostByte => {
                self.push_in_byte(via.sr_value());
                via.complete_sr_shift();
            }
            PendingSrAction::NotifyResponseReady => {
                via.set_input_b_bit(TREQ_BIT_INDEX, false);
                via.load_sr_from_external(0);
            }
            PendingSrAction::ClockCudaByte => {
                if self.out_idx < self.out_buf.len() {
                    let byte = self.out_buf[self.out_idx];
                    self.out_idx += 1;
                    if self.out_idx >= self.out_buf.len() && self.i2c_stream_addr7.is_none() {
                        // Raise TREQ# before raising IFR[2] so host detects end-of-packet.
                        via.set_input_b_bit(TREQ_BIT_INDEX, true);
                    }
                    via.load_sr_from_external(byte);
                } else if let Some(addr7) = self.i2c_stream_addr7 {
                    let mut byte = [0u8; 1];
                    if self.i2c_bus.read(addr7, &mut byte) {
                        via.load_sr_from_external(byte[0]);
                    } else {
                        self.i2c_stream_addr7 = None;
                        via.set_input_b_bit(TREQ_BIT_INDEX, true);
                        via.load_sr_from_external(0);
                    }
                } else {
                    via.set_input_b_bit(TREQ_BIT_INDEX, true);
                    via.load_sr_from_external(0);
                }
            }
            PendingSrAction::NotifyEndOfTransfer => {
                via.set_input_b_bit(TREQ_BIT_INDEX, true);
                via.load_sr_from_external(0);
            }
        }
    }

    fn schedule(&mut self, action: PendingSrAction, now: VirtTime) {
        self.pending_action = action;
        self.pending_sr_at = Some(now.saturating_add(CUDA_SR_DELAY_NS));
    }

    fn clear_schedule(&mut self) {
        self.pending_action = PendingSrAction::None;
        self.pending_sr_at = None;
    }

    fn push_in_byte(&mut self, byte: u8) {
        if self.in_buf.len() < MAX_PACKET_LEN {
            self.in_buf.push(byte);
        }
    }

    fn execute_packet(&mut self, now: VirtTime) {
        self.i2c_stream_addr7 = None;
        self.out_buf.clear();
        self.out_idx = 0;

        let packet = std::mem::take(&mut self.in_buf);
        if packet.is_empty() {
            return;
        }

        let pkt_type = packet[0];
        match pkt_type {
            PKT_ADB => {
                let adb_cmd = packet.get(1).copied().unwrap_or(0);
                // No ADB device attached: return empty timeout reply.
                self.out_buf.extend_from_slice(&[PKT_ADB, 0x00, adb_cmd]);
            }
            PKT_CUDA => {
                let cmd = packet.get(1).copied().unwrap_or(0);
                let args = if packet.len() > 2 { &packet[2..] } else { &[] };
                self.execute_cuda_command(cmd, args, now);
            }
            other => {
                self.out_buf
                    .extend_from_slice(&[PKT_ERROR, ERR_UNKNOWN_PKT, other]);
            }
        }
    }

    fn execute_cuda_command(&mut self, cmd: u8, args: &[u8], now: VirtTime) {
        match cmd {
            CMD_WARM_START | CMD_MS_RESET | CMD_SEND_DFAC | CMD_SET_IPL | CMD_WAKEUP
            | CMD_TIMER_TICKLE => {
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_AUTOPOLL => {
                if let Some(&en) = args.first() {
                    self.autopoll = en != 0;
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_GET_6805_ADDR => {
                let addr = if args.len() >= 2 {
                    u16::from_be_bytes([args[0], args[1]])
                } else {
                    0
                };
                let val = if (0x0100..=0x01FF).contains(&addr) {
                    self.pram[(addr - 0x0100) as usize]
                } else {
                    0
                };
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd, val]);
            }
            CMD_SET_6805_ADDR => {
                if args.len() >= 3 {
                    let addr = u16::from_be_bytes([args[0], args[1]]);
                    if (0x0100..=0x01FF).contains(&addr) {
                        self.pram[(addr - 0x0100) as usize] = args[2];
                    }
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_GET_TIME => {
                let secs = self.current_rtc_secs(now).to_be_bytes();
                self.out_buf
                    .extend_from_slice(&[PKT_CUDA, 0x00, cmd, secs[0], secs[1], secs[2], secs[3]]);
            }
            CMD_SET_TIME => {
                if args.len() >= 4 {
                    let target = u32::from_be_bytes([args[0], args[1], args[2], args[3]]);
                    let elapsed = (now.as_nanos() / 1_000_000_000) as u32;
                    self.rtc_base_secs = target.wrapping_sub(elapsed);
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_GET_PRAM => {
                let idx = args.get(1).copied().unwrap_or(0) as usize;
                let val = self.pram[idx];
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd, val]);
            }
            CMD_SET_PRAM => {
                if args.len() >= 3 {
                    let idx = args[1] as usize;
                    self.pram[idx] = args[2];
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_POWERDOWN => {
                if let Some(sink) = &self.power_sink {
                    sink.request(PowerSignal::PowerOff);
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_POWERUP_TIME => {
                if args.len() >= 4 {
                    self.powerup_time = u32::from_be_bytes([args[0], args[1], args[2], args[3]]);
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_RESET_SYSTEM => {
                if let Some(sink) = &self.power_sink {
                    sink.request(PowerSignal::HardReset);
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_FILE_SERVER_FLAG => {
                if let Some(&flag) = args.first() {
                    self.file_server_flag = flag;
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_SET_AUTO_RATE => {
                if let Some(&rate) = args.first() {
                    self.auto_rate = rate;
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_GET_AUTO_RATE => {
                self.out_buf
                    .extend_from_slice(&[PKT_CUDA, 0x00, cmd, self.auto_rate]);
            }
            CMD_SET_DEVICE_LIST => {
                if args.len() >= 2 {
                    self.device_list = u16::from_be_bytes([args[0], args[1]]);
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_GET_DEVICE_LIST => {
                let bytes = self.device_list.to_be_bytes();
                self.out_buf
                    .extend_from_slice(&[PKT_CUDA, 0x00, cmd, bytes[0], bytes[1]]);
            }
            CMD_SET_ONE_SECOND_MODE => {
                if let Some(&mode) = args.first() {
                    self.one_second_mode = mode;
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_SET_POWER_MESSAGES => {
                if let Some(&msg) = args.first() {
                    self.power_messages = msg;
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_GET_SET_IIC => {
                let Some(&addr_8bit) = args.first() else {
                    self.out_buf
                        .extend_from_slice(&[PKT_ERROR, ERR_IIC_NACK, PKT_CUDA, cmd]);
                    return;
                };
                let addr7 = addr_8bit >> 1;
                let is_read = (addr_8bit & 1) != 0;
                if is_read {
                    let mut byte = [0u8; 1];
                    if self.i2c_bus.read(addr7, &mut byte) {
                        self.i2c_stream_addr7 = Some(addr7);
                        self.out_buf
                            .extend_from_slice(&[PKT_CUDA, 0x00, cmd, byte[0]]);
                    } else {
                        self.out_buf
                            .extend_from_slice(&[PKT_ERROR, ERR_IIC_NACK, PKT_CUDA, cmd]);
                    }
                } else if self.i2c_bus.write(addr7, &args[1..]) {
                    self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
                } else {
                    self.out_buf
                        .extend_from_slice(&[PKT_ERROR, ERR_IIC_NACK, PKT_CUDA, cmd]);
                }
            }
            CMD_COMBINED_FORMAT_IIC => {
                if args.len() < 2 {
                    self.out_buf
                        .extend_from_slice(&[PKT_ERROR, ERR_IIC_NACK, PKT_CUDA, cmd]);
                    return;
                }
                let write_addr7 = args[0] >> 1;
                let subaddr = args[1];
                let read_addr7 = args.get(2).copied().unwrap_or(args[0] | 1) >> 1;
                let mut byte = [0u8; 1];
                let ok = if write_addr7 == read_addr7 {
                    self.i2c_bus
                        .combined_read(write_addr7, &[subaddr], &mut byte)
                } else {
                    self.i2c_bus.write(write_addr7, &[subaddr])
                        && self.i2c_bus.read(read_addr7, &mut byte)
                };
                if ok {
                    self.i2c_stream_addr7 = Some(read_addr7);
                    self.out_buf
                        .extend_from_slice(&[PKT_CUDA, 0x00, cmd, byte[0]]);
                } else {
                    self.out_buf
                        .extend_from_slice(&[PKT_ERROR, ERR_IIC_NACK, PKT_CUDA, cmd]);
                }
            }
            _ => {
                self.out_buf
                    .extend_from_slice(&[PKT_ERROR, ERR_UNKNOWN_CMD, PKT_CUDA, cmd]);
            }
        }
    }
}

impl Snapshotable for Cuda {
    fn snapshot_id(&self) -> &'static str {
        "pmu.cuda"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.phase as u8)?;
        writer.write_bool(self.last_tip_low)?;
        writer.write_bool(self.last_tack)?;
        writer.write_u8(self.pending_action as u8)?;
        match self.pending_sr_at {
            Some(t) => {
                writer.write_bool(true)?;
                writer.write_u64(t.as_nanos())?;
            }
            None => {
                writer.write_bool(false)?;
            }
        }
        writer.write_bytes(&self.in_buf)?;
        writer.write_bytes(&self.out_buf)?;
        writer.write_u32(self.out_idx as u32)?;
        writer.write_u32(self.rtc_base_secs)?;
        writer.write_u32(self.powerup_time)?;
        writer.write_bytes(&self.pram)?;
        writer.write_bool(self.autopoll)?;
        writer.write_u8(self.auto_rate)?;
        writer.write_u16(self.device_list)?;
        writer.write_u8(self.file_server_flag)?;
        writer.write_u8(self.one_second_mode)?;
        writer.write_u8(self.power_messages)?;
        match self.i2c_stream_addr7 {
            Some(addr7) => {
                writer.write_bool(true)?;
                writer.write_u8(addr7)?;
            }
            None => {
                writer.write_bool(false)?;
            }
        }
        self.i2c_bus.save_state(writer)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.phase = TransferPhase::from_u8(reader.read_u8()?)?;
        self.last_tip_low = reader.read_bool()?;
        self.last_tack = reader.read_bool()?;
        self.pending_action = PendingSrAction::from_u8(reader.read_u8()?)?;
        self.pending_sr_at = if reader.read_bool()? {
            Some(VirtTime::from_nanos(reader.read_u64()?))
        } else {
            None
        };
        let in_buf = reader.read_bytes()?;
        let out_buf = reader.read_bytes()?;
        let out_idx = reader.read_u32()? as usize;
        if out_idx > out_buf.len() {
            return Err(SnapshotError::CorruptData("cuda out_idx exceeds out_buf"));
        }
        self.in_buf = in_buf;
        self.out_buf = out_buf;
        self.out_idx = out_idx;
        self.rtc_base_secs = reader.read_u32()?;
        self.powerup_time = reader.read_u32()?;
        let pram = reader.read_bytes()?;
        if pram.len() != PRAM_SIZE {
            return Err(SnapshotError::CorruptData("cuda pram must be 256 bytes"));
        }
        self.pram.copy_from_slice(&pram);
        self.autopoll = reader.read_bool()?;
        self.auto_rate = reader.read_u8()?;
        self.device_list = reader.read_u16()?;
        self.file_server_flag = reader.read_u8()?;
        self.one_second_mode = reader.read_u8()?;
        self.power_messages = reader.read_u8()?;
        self.i2c_stream_addr7 = if reader.read_bool()? {
            Some(reader.read_u8()?)
        } else {
            None
        };
        self.i2c_bus
            .load_state(self.i2c_bus.snapshot_version(), reader)?;
        Ok(())
    }
}

/// Composite pairing of Heathrow `VIA1` ([`Via6522`]) wired directly to an Apple [`Cuda`].
pub struct ViaCuda {
    via: Via6522,
    cuda: Cuda,
}

impl ViaCuda {
    pub fn new(
        irq_sink: Option<Arc<dyn IrqSink>>,
        irq_id: IrqId,
        power_sink: Option<Arc<dyn PowerSink>>,
        initial_rtc_mac_secs: u32,
    ) -> Self {
        Self::with_i2c_bus(
            irq_sink,
            irq_id,
            power_sink,
            initial_rtc_mac_secs,
            I2cBus::new(),
        )
    }

    pub fn with_i2c_bus(
        irq_sink: Option<Arc<dyn IrqSink>>,
        irq_id: IrqId,
        power_sink: Option<Arc<dyn PowerSink>>,
        initial_rtc_mac_secs: u32,
        i2c_bus: I2cBus,
    ) -> Self {
        let mut via = Via6522::new(irq_sink, irq_id);
        let mut cuda = Cuda::with_i2c_bus(initial_rtc_mac_secs, power_sink, i2c_bus);
        cuda.reset(&mut via);
        Self { via, cuda }
    }

    pub fn reset(&mut self, now: VirtTime) {
        self.via.reset(now);
        self.cuda.reset(&mut self.via);
    }

    pub fn via(&self) -> &Via6522 {
        &self.via
    }

    pub fn via_mut(&mut self) -> &mut Via6522 {
        &mut self.via
    }

    pub fn cuda(&self) -> &Cuda {
        &self.cuda
    }

    pub fn cuda_mut(&mut self) -> &mut Cuda {
        &mut self.cuda
    }

    /// Reads `VIA1` register `register & 0xF` at `now`, advancing timers and pending Cuda shifts.
    pub fn read_reg(&mut self, register: u8, now: VirtTime) -> u8 {
        self.tick(now);
        self.via.read_reg(register, now)
    }

    /// Writes `VIA1` register `register & 0xF` at `now` and synchronizes Cuda's `Port B` / `SR`
    /// handshake lines.
    pub fn write_reg(&mut self, register: u8, value: u8, now: VirtTime) {
        self.tick(now);
        self.via.write_reg(register, value, now);
        if matches!(register & 0x0F, reg::ORB | reg::DDRB | reg::ACR) {
            self.cuda.sync_with_via(&mut self.via, now);
        }
    }

    /// Advances both `VIA1` timers and any scheduled Cuda shift-register completion to `now`.
    pub fn tick(&mut self, now: VirtTime) {
        self.via.tick(now);
        self.cuda.tick(&mut self.via, now);
    }

    /// Returns the earliest `VirtTime` deadline across `VIA1` timers and Cuda `SR` handshakes.
    pub fn next_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        match (self.via.next_deadline(now), self.cuda.next_deadline()) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
    }
}

impl Snapshotable for ViaCuda {
    fn snapshot_id(&self) -> &'static str {
        "pmu.via_cuda"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        self.via.save_state(writer)?;
        self.cuda.save_state(writer)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.via.load_state(self.via.snapshot_version(), reader)?;
        self.cuda.load_state(self.cuda.snapshot_version(), reader)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use super::*;
    use crate::irq::heathrow::{HeathrowIrq, line};
    use crate::pmu::via6522::irq_bit;

    #[derive(Default)]
    struct MockPowerSink {
        signals: Mutex<Vec<PowerSignal>>,
    }

    impl PowerSink for MockPowerSink {
        fn request(&self, signal: PowerSignal) {
            self.signals.lock().unwrap().push(signal);
        }
    }

    /// Initializes VIA1 Port B idle high (`TIP# = 1, TACK = 1`) before configuring `DDRB`
    /// outputs, matching Open Firmware and Linux `via-cuda.c` initialization order.
    fn init_via_cuda(vc: &mut ViaCuda, now: VirtTime) {
        vc.write_reg(reg::ORB, BIT_TIP | BIT_TACK, now);
        vc.write_reg(reg::DDRB, BIT_TACK | BIT_TIP, now);
        vc.write_reg(reg::IER, irq_bit::ANY | irq_bit::SR, now);
    }

    /// Drives the exact 3-wire + SR protocol as a guest driver (Open Firmware / Linux `via-cuda`)
    /// to send `tx` and collect up to `max_rx` response bytes (or until `TREQ#` rises).
    fn exchange_packet_limit(
        vc: &mut ViaCuda,
        tx: &[u8],
        now: &mut VirtTime,
        max_rx: Option<usize>,
    ) -> Vec<u8> {
        // Shift Out external CB1 (ACR[4:2] = 111 -> 0x1C), load byte 0, pull TIP# = 0, TACK = 1.
        vc.write_reg(reg::ACR, 0x1C, *now);
        vc.write_reg(reg::SR, tx[0], *now);
        let mut tack = BIT_TACK;
        vc.write_reg(reg::ORB, tack, *now);

        for &byte in &tx[1..] {
            *now = vc.next_deadline(*now).expect("host tx byte deadline");
            vc.tick(*now);
            assert_ne!(vc.read_reg(reg::IFR, *now) & irq_bit::SR, 0);
            vc.write_reg(reg::SR, byte, *now);
            tack ^= BIT_TACK;
            vc.write_reg(reg::ORB, tack, *now);
        }

        // Wait for final TX byte shift completion, then deassert TIP# = 1, TACK = 1, ACR = Shift In.
        *now = vc.next_deadline(*now).expect("final host tx deadline");
        vc.tick(*now);
        assert_ne!(vc.read_reg(reg::IFR, *now) & irq_bit::SR, 0);
        vc.write_reg(reg::ACR, 0x0C, *now);
        vc.write_reg(reg::ORB, BIT_TIP | BIT_TACK, *now);

        // Wait for Cuda's response-ready notification (IFR[2] with TREQ# == 0).
        *now = vc.next_deadline(*now).expect("response ready deadline");
        vc.tick(*now);
        assert_ne!(vc.read_reg(reg::IFR, *now) & irq_bit::SR, 0);
        let _ = vc.read_reg(reg::SR, *now); // dummy read clears IFR[2]
        assert_eq!(vc.read_reg(reg::ORB, *now) & (1 << TREQ_BIT_INDEX), 0);

        // Pull TIP# = 0, TACK = 1 to begin reading response bytes.
        let mut rx = Vec::new();
        tack = BIT_TACK;
        vc.write_reg(reg::ORB, tack, *now);
        loop {
            *now = vc.next_deadline(*now).expect("cuda rx byte deadline");
            vc.tick(*now);
            assert_ne!(vc.read_reg(reg::IFR, *now) & irq_bit::SR, 0);
            let b = vc.read_reg(reg::SR, *now);
            rx.push(b);
            if (vc.read_reg(reg::ORB, *now) & (1 << TREQ_BIT_INDEX)) != 0
                || max_rx.is_some_and(|limit| rx.len() >= limit)
            {
                break;
            }
            tack ^= BIT_TACK;
            vc.write_reg(reg::ORB, tack, *now);
        }

        // End receive (TIP# = 1, TACK = 1) and consume trailing dummy SR completion.
        vc.write_reg(reg::ORB, BIT_TIP | BIT_TACK, *now);
        *now = vc.next_deadline(*now).expect("read_done trailing deadline");
        vc.tick(*now);
        assert_ne!(vc.read_reg(reg::IFR, *now) & irq_bit::SR, 0);
        let _ = vc.read_reg(reg::SR, *now);
        rx
    }

    fn exchange_packet(vc: &mut ViaCuda, tx: &[u8], now: &mut VirtTime) -> Vec<u8> {
        exchange_packet_limit(vc, tx, now, None)
    }

    #[test]
    fn cuda_pram_rtc_i2c_adb_and_power_commands_work_over_via1_handshake() {
        let pic = Arc::new(HeathrowIrq::new());
        let power = Arc::new(MockPowerSink::default());
        let mut vc = ViaCuda::new(
            Some(pic),
            line::VIA_CUDA,
            Some(power.clone()),
            DEFAULT_RTC_MAC_SECS,
        );
        let mut now = VirtTime::ZERO;
        init_via_cuda(&mut vc, now);

        // SET_PRAM[0x42] = 0xAB, then GET_PRAM[0x42].
        assert_eq!(
            exchange_packet(
                &mut vc,
                &[PKT_CUDA, CMD_SET_PRAM, 0x00, 0x42, 0xAB],
                &mut now
            ),
            vec![PKT_CUDA, 0x00, CMD_SET_PRAM]
        );
        assert_eq!(
            exchange_packet(&mut vc, &[PKT_CUDA, CMD_GET_PRAM, 0x00, 0x42], &mut now),
            vec![PKT_CUDA, 0x00, CMD_GET_PRAM, 0xAB]
        );

        // Advance virtual clock by 10 seconds and verify GET_TIME increments deterministically.
        now = now.saturating_add(10_000_000_000);
        let expected = (DEFAULT_RTC_MAC_SECS + 10).to_be_bytes();
        assert_eq!(
            exchange_packet(&mut vc, &[PKT_CUDA, CMD_GET_TIME], &mut now),
            vec![
                PKT_CUDA,
                0x00,
                CMD_GET_TIME,
                expected[0],
                expected[1],
                expected[2],
                expected[3]
            ]
        );

        // ADB packet with no attached devices returns standard empty timeout response.
        assert_eq!(
            exchange_packet(&mut vc, &[PKT_ADB, 0x2C], &mut now),
            vec![PKT_ADB, 0x00, 0x2C]
        );

        // Verify Cuda idle sync handshake (TIP#=1, TACK 1->0 pulls TREQ# low; TACK 0->1 releases).
        vc.write_reg(reg::ORB, BIT_TIP, now);
        assert_eq!(vc.read_reg(reg::ORB, now) & (1 << TREQ_BIT_INDEX), 0);
        now = vc.next_deadline(now).expect("sync low deadline");
        vc.tick(now);
        assert_ne!(vc.read_reg(reg::IFR, now) & irq_bit::SR, 0);
        let _ = vc.read_reg(reg::SR, now);
        vc.write_reg(reg::ORB, BIT_TIP | BIT_TACK, now);
        assert_ne!(vc.read_reg(reg::ORB, now) & (1 << TREQ_BIT_INDEX), 0);
        now = vc.next_deadline(now).expect("sync high deadline");
        vc.tick(now);
        assert_ne!(vc.read_reg(reg::IFR, now) & irq_bit::SR, 0);
        let _ = vc.read_reg(reg::SR, now);

        // Attach a 128 MiB SDRAM SPD EEPROM at 7-bit 0x50 (8-bit 0xA0/0xA1) and test I2C paths.
        use crate::i2c::spd::SdramSpdEeprom;
        assert!(
            vc.cuda_mut()
                .i2c_bus_mut()
                .attach(0x50, Box::new(SdramSpdEeprom::for_pc100_dimm(128).unwrap()))
        );

        // Combined-format streaming I2C read of 4 SPD bytes [2..=5]: SDRAM(4), rows(12), cols(9), ranks(2).
        assert_eq!(
            exchange_packet_limit(
                &mut vc,
                &[PKT_CUDA, CMD_COMBINED_FORMAT_IIC, 0xA0, 0x02, 0xA1],
                &mut now,
                Some(7)
            ),
            vec![PKT_CUDA, 0x00, CMD_COMBINED_FORMAT_IIC, 0x04, 12, 9, 2]
        );
        assert_eq!(
            exchange_packet_limit(
                &mut vc,
                &[PKT_CUDA, CMD_COMBINED_FORMAT_IIC, 0xA0, 0x1F, 0xA1],
                &mut now,
                Some(4)
            ),
            vec![PKT_CUDA, 0x00, CMD_COMBINED_FORMAT_IIC, 0x10]
        );

        // GET_SET_IIC write subaddr 0x05 (ranks = 2), then sequential read.
        assert_eq!(
            exchange_packet(&mut vc, &[PKT_CUDA, CMD_GET_SET_IIC, 0xA0, 0x05], &mut now),
            vec![PKT_CUDA, 0x00, CMD_GET_SET_IIC]
        );
        assert_eq!(
            exchange_packet_limit(
                &mut vc,
                &[PKT_CUDA, CMD_GET_SET_IIC, 0xA1],
                &mut now,
                Some(4)
            ),
            vec![PKT_CUDA, 0x00, CMD_GET_SET_IIC, 0x02]
        );

        // Unpopulated slot at 7-bit 0x51 (8-bit 0xA2/0xA3) returns Cuda I2C NACK error packet.
        assert_eq!(
            exchange_packet(
                &mut vc,
                &[PKT_CUDA, CMD_COMBINED_FORMAT_IIC, 0xA2, 0x02, 0xA3],
                &mut now
            ),
            vec![PKT_ERROR, ERR_IIC_NACK, PKT_CUDA, CMD_COMBINED_FORMAT_IIC]
        );

        // RESET_SYSTEM and POWERDOWN forward signals to PowerSink.
        assert_eq!(
            exchange_packet(&mut vc, &[PKT_CUDA, CMD_RESET_SYSTEM], &mut now),
            vec![PKT_CUDA, 0x00, CMD_RESET_SYSTEM]
        );
        assert_eq!(
            exchange_packet(&mut vc, &[PKT_CUDA, CMD_POWERDOWN], &mut now),
            vec![PKT_CUDA, 0x00, CMD_POWERDOWN]
        );
        assert_eq!(
            *power.signals.lock().unwrap(),
            vec![PowerSignal::HardReset, PowerSignal::PowerOff]
        );
    }
}
