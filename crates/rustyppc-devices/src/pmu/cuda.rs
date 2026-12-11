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
//! Explicit `ADB` transactions (`PKT_ADB`), event-driven `ADB` autopoll over an attached
//! [`AdbBus`], and 1 Hz RTC timer packets (`SET_ONE_SECOND_MODE`, `0x1B`) are supported.
//!
//! # Unimplemented Hardware Scope
//!
//! - **Personality Card `I2C` peripherals**: `GET_SET_IIC` (`0x22`) and `COMBINED_FORMAT_IIC`
//!   (`0x25`) dispatch over an attached [`I2cBus`]; board builders mount `SDRAM` `SPD` `EEPROM`s
//!   and future audio/video `I2C` codecs on that bus, while unpopulated addresses return `NACK`.
//! - **68HC05 internal ROM / timer execution**: `GET_6805_ADDR` (`0x02`) and `SET_6805_ADDR`
//!   (`0x08`) expose only the 256-byte PRAM window and zeroed stub addresses rather than an
//!   emulated `68HC05` MCU core.

use std::sync::{Arc, Mutex};

use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::adb::{AdbBus, AdbCommand};
use crate::i2c::I2cBus;
use crate::pmu::via6522::{Via6522, reg};
use crate::pmu::{PowerSignal, PowerSink};

/// Deterministic virtual delay (`50 us`) for one 8-bit Cuda shift-register handshake.
pub const CUDA_SR_DELAY_NS: u64 = 50_000;

/// Default RTC start time: `1998-01-01 00:00:00 UTC` in Macintosh epoch seconds (since `1904-01-01`).
pub const DEFAULT_RTC_MAC_SECS: u32 = 2_966_457_600;

/// Capacity of Cuda's battery-backed Parameter RAM in bytes.
pub const PRAM_SIZE: usize = 256;
const MAX_PACKET_LEN: usize = 64;
const ADB_STATUS_TIMEOUT: u8 = 0x02;
const ADB_STATUS_AUTOPOLL: u8 = 0x40;

// VIA1 Port B handshake bit assignments (`PB3 = TREQ#`, `PB4 = TACK`, `PB5 = TIP#`).
const TREQ_BIT_INDEX: u8 = 3;
const BIT_TACK: u8 = 1 << 4;
const BIT_TIP: u8 = 1 << 5;

// Cuda packet types (byte 0).
const PKT_ADB: u8 = 0x00;
const PKT_CUDA: u8 = 0x01;
const PKT_ERROR: u8 = 0x02;
const PKT_TIMER: u8 = 0x03;

const ONE_SEC_NS: u64 = 1_000_000_000;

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

/// Apple Cuda protocol engine, deterministic RTC, `ADB`/`I2C` master, and 256-byte PRAM.
pub struct Cuda {
    phase: TransferPhase,
    last_tip_low: bool,
    last_tack: bool,
    pending_action: PendingSrAction,
    pending_sr_at: Option<VirtTime>,
    autopoll_at: Option<VirtTime>,
    in_buf: Vec<u8>,
    out_buf: Vec<u8>,
    out_idx: usize,
    rtc_base_secs: u32,
    powerup_time: u32,
    pram: Arc<Mutex<[u8; PRAM_SIZE]>>,
    autopoll: bool,
    auto_rate: u8,
    device_list: u16,
    file_server_flag: u8,
    one_second_mode: u8,
    last_one_sec_sent: Option<u64>,
    power_messages: u8,
    power_sink: Option<Arc<dyn PowerSink>>,
    i2c_bus: I2cBus,
    adb_bus: Arc<Mutex<AdbBus>>,
    /// Active 7-bit `I2C` slave address for an in-flight streaming read (terminated when host
    /// deasserts `TIP#` high).
    i2c_stream_addr7: Option<u8>,
    trace: Arc<dyn TraceSink>,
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
        Self::with_buses(
            initial_rtc_mac_secs,
            power_sink,
            i2c_bus,
            Arc::new(Mutex::new(AdbBus::new())),
            None,
        )
    }

    pub fn with_buses(
        initial_rtc_mac_secs: u32,
        power_sink: Option<Arc<dyn PowerSink>>,
        i2c_bus: I2cBus,
        adb_bus: Arc<Mutex<AdbBus>>,
        initial_pram: Option<&[u8]>,
    ) -> Self {
        let mut pram_bytes = [0u8; PRAM_SIZE];
        if let Some(src) = initial_pram {
            let len = src.len().min(PRAM_SIZE);
            pram_bytes[..len].copy_from_slice(&src[..len]);
        }
        Self {
            phase: TransferPhase::Idle,
            last_tip_low: false,
            last_tack: true,
            pending_action: PendingSrAction::None,
            pending_sr_at: None,
            autopoll_at: None,
            in_buf: Vec::with_capacity(MAX_PACKET_LEN),
            out_buf: Vec::with_capacity(MAX_PACKET_LEN),
            out_idx: 0,
            rtc_base_secs: initial_rtc_mac_secs,
            powerup_time: 0,
            pram: Arc::new(Mutex::new(pram_bytes)),
            autopoll: false,
            auto_rate: 11,
            device_list: 0,
            file_server_flag: 0,
            one_second_mode: 0,
            last_one_sec_sent: None,
            power_messages: 0,
            power_sink,
            i2c_bus,
            adb_bus,
            i2c_stream_addr7: None,
            trace: Arc::new(NullTrace),
        }
    }

    pub fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        self.trace = trace;
    }

    pub fn i2c_bus(&self) -> &I2cBus {
        &self.i2c_bus
    }

    pub fn i2c_bus_mut(&mut self) -> &mut I2cBus {
        &mut self.i2c_bus
    }

    pub fn adb_bus(&self) -> &Arc<Mutex<AdbBus>> {
        &self.adb_bus
    }

    /// Returns a shared handle to Cuda's 256-byte PRAM for out-of-band persistence exports.
    pub fn pram_handle(&self) -> Arc<Mutex<[u8; PRAM_SIZE]>> {
        Arc::clone(&self.pram)
    }

    /// Resets transient wire protocol state while preserving battery-backed PRAM and RTC base.
    pub fn reset(&mut self, via: &mut Via6522) {
        self.phase = TransferPhase::Idle;
        self.last_tip_low = false;
        self.last_tack = true;
        self.pending_action = PendingSrAction::None;
        self.pending_sr_at = None;
        self.autopoll_at = None;
        self.in_buf.clear();
        self.out_buf.clear();
        self.out_idx = 0;
        self.autopoll = false;
        self.one_second_mode = 0;
        self.last_one_sec_sent = None;
        self.i2c_stream_addr7 = None;
        self.i2c_bus.reset();
        self.adb_bus.lock().unwrap().reset();
        via.set_input_b_bit(TREQ_BIT_INDEX, true);
    }

    /// Copies the current 256-byte PRAM contents.
    pub fn export_pram(&self) -> [u8; PRAM_SIZE] {
        *self.pram.lock().unwrap()
    }

    /// Replaces the 256-byte PRAM contents from `src`, zero-padding any trailing bytes.
    pub fn load_pram(&mut self, src: &[u8]) {
        let mut pram = self.pram.lock().unwrap();
        let len = src.len().min(PRAM_SIZE);
        pram[..len].copy_from_slice(&src[..len]);
        if len < PRAM_SIZE {
            pram[len..].fill(0);
        }
    }

    /// Returns the deterministic Macintosh-epoch RTC timestamp (seconds since `1904-01-01`).
    pub fn current_rtc_secs(&self, now: VirtTime) -> u32 {
        let elapsed_secs = (now.as_nanos() / 1_000_000_000) as u32;
        self.rtc_base_secs.wrapping_add(elapsed_secs)
    }

    pub fn next_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        let mut earliest = match (self.pending_sr_at, self.autopoll_at) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        };
        if let Some(one_sec) = self.next_one_second_deadline(now) {
            earliest = Some(earliest.map_or(one_sec, |e| e.min(one_sec)));
        }
        earliest
    }

    fn next_one_second_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        if (self.one_second_mode & 0x03) == 0
            || self.phase != TransferPhase::Idle
            || !self.out_buf.is_empty()
        {
            return None;
        }
        let cur_sec = now.as_nanos() / ONE_SEC_NS;
        match self.last_one_sec_sent {
            Some(last) if cur_sec > last => Some(now),
            _ => Some(VirtTime::from_nanos(
                cur_sec.saturating_add(1).saturating_mul(ONE_SEC_NS),
            )),
        }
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
        } else if !tip_low && tack != self.last_tack {
            // Host toggled TACK while TIP# is deasserted (Cuda idle sync / abort handshake):
            // TACK 1->0 aborts any pending response, pulls TREQ# low, and clocks an SR completion;
            // TACK 0->1 returns to Idle, releases TREQ# high, and clocks the closing SR completion.
            self.i2c_stream_addr7 = None;
            self.in_buf.clear();
            self.out_buf.clear();
            self.out_idx = 0;
            self.phase = TransferPhase::Idle;
            if !tack {
                via.set_input_b_bit(TREQ_BIT_INDEX, false);
                self.schedule(PendingSrAction::NotifyResponseReady, now);
            } else {
                via.set_input_b_bit(TREQ_BIT_INDEX, true);
                self.schedule(PendingSrAction::NotifyEndOfTransfer, now);
            }
        }

        if self.phase != TransferPhase::Idle || self.pending_sr_at.is_some() {
            self.autopoll_at = None;
        }
        self.last_tip_low = tip_low;
        self.last_tack = tack;
    }

    /// Fires any pending Cuda shift-register completion or `ADB` autopoll deadline at or before
    /// `now`, and arms event-driven autopoll when idle with queued `ADB` input.
    pub fn tick(&mut self, via: &mut Via6522, now: VirtTime) {
        if let Some(deadline) = self.pending_sr_at {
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

        if self.pending_sr_at.is_none()
            && self.phase == TransferPhase::Idle
            && self.out_buf.is_empty()
        {
            if (self.one_second_mode & 0x03) != 0 {
                let cur_sec = now.as_nanos() / ONE_SEC_NS;
                match self.last_one_sec_sent {
                    None => {
                        self.last_one_sec_sent = Some(cur_sec);
                    }
                    Some(last) if cur_sec > last => {
                        self.last_one_sec_sent = Some(cur_sec);
                        self.out_buf.clear();
                        self.out_idx = 0;
                        if (self.one_second_mode & 0x02) != 0 {
                            let secs = self.current_rtc_secs(now).to_be_bytes();
                            self.out_buf.extend_from_slice(&[
                                PKT_CUDA,
                                0x00,
                                CMD_GET_TIME,
                                secs[0],
                                secs[1],
                                secs[2],
                                secs[3],
                            ]);
                        } else {
                            self.out_buf.extend_from_slice(&[PKT_TIMER, 0x00, 0x00]);
                        }
                        self.autopoll_at = None;
                        via.set_input_b_bit(TREQ_BIT_INDEX, false);
                        self.phase = TransferPhase::ResponsePending;
                        self.schedule(PendingSrAction::NotifyResponseReady, now);
                        return;
                    }
                    Some(_) => {}
                }
            }
            if let Some(ap_deadline) = self.autopoll_at {
                if !self.autopoll {
                    self.autopoll_at = None;
                } else if now >= ap_deadline {
                    self.autopoll_at = None;
                    let polled = self.adb_bus.lock().unwrap().autopoll_next(self.device_list);
                    if let Some((adb_cmd, data)) = polled {
                        self.out_buf.clear();
                        self.out_idx = 0;
                        self.out_buf
                            .extend_from_slice(&[PKT_ADB, ADB_STATUS_AUTOPOLL, adb_cmd]);
                        self.out_buf.extend_from_slice(&data);
                        via.set_input_b_bit(TREQ_BIT_INDEX, false);
                        self.phase = TransferPhase::ResponsePending;
                        self.schedule(PendingSrAction::NotifyResponseReady, now);
                    }
                }
            } else {
                self.schedule_autopoll_if_ready(now);
            }
        }
    }

    fn schedule_autopoll_if_ready(&mut self, now: VirtTime) {
        if !self.autopoll
            || self.phase != TransferPhase::Idle
            || !self.out_buf.is_empty()
            || self.pending_sr_at.is_some()
            || self.autopoll_at.is_some()
        {
            return;
        }
        if self
            .adb_bus
            .lock()
            .unwrap()
            .has_pending_data(self.device_list)
        {
            let interval_ns = u64::from(self.auto_rate.max(1)) * 1_000_000;
            self.autopoll_at = Some(now.saturating_add(interval_ns));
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
                let adb_data = if packet.len() > 2 { &packet[2..] } else { &[] };
                let reply = self.adb_bus.lock().unwrap().execute(adb_cmd, adb_data);
                let flags = if matches!(AdbCommand::decode(adb_cmd), AdbCommand::Talk { .. })
                    && reply.is_none()
                {
                    ADB_STATUS_TIMEOUT
                } else {
                    0x00
                };
                self.out_buf.extend_from_slice(&[PKT_ADB, flags, adb_cmd]);
                if let Some(ref bytes) = reply {
                    self.out_buf.extend_from_slice(bytes);
                }
                if self
                    .trace
                    .is_enabled(TraceSubsystem::PMU, TraceLevel::Debug)
                {
                    let reply_len = reply.as_ref().map_or(0, Vec::len);
                    self.trace.record(
                        now,
                        None,
                        TraceSubsystem::PMU,
                        TraceLevel::Debug,
                        TraceKind::Text(format!(
                            "Cuda ADB cmd={adb_cmd:#04X} tx={}B rx={}B",
                            adb_data.len(),
                            reply_len
                        )),
                    );
                }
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
                    let next = en != 0;
                    if next != self.autopoll
                        && self.trace.is_enabled(TraceSubsystem::PMU, TraceLevel::Info)
                    {
                        self.trace.record(
                            now,
                            None,
                            TraceSubsystem::PMU,
                            TraceLevel::Info,
                            TraceKind::Text(format!(
                                "Cuda ADB autopoll {}",
                                if next { "enabled" } else { "disabled" }
                            )),
                        );
                    }
                    self.autopoll = next;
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
                    self.pram.lock().unwrap()[(addr - 0x0100) as usize]
                } else {
                    0
                };
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd, val]);
            }
            CMD_SET_6805_ADDR => {
                if args.len() >= 3 {
                    let addr = u16::from_be_bytes([args[0], args[1]]);
                    if (0x0100..=0x01FF).contains(&addr) {
                        self.pram.lock().unwrap()[(addr - 0x0100) as usize] = args[2];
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
                    if self.trace.is_enabled(TraceSubsystem::PMU, TraceLevel::Info) {
                        self.trace.record(
                            now,
                            None,
                            TraceSubsystem::PMU,
                            TraceLevel::Info,
                            TraceKind::Text(format!("Cuda RTC set to {target:#010X}")),
                        );
                    }
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_GET_PRAM => {
                let idx = args.get(1).copied().unwrap_or(0) as usize;
                let val = self.pram.lock().unwrap()[idx];
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd, val]);
            }
            CMD_SET_PRAM => {
                if args.len() >= 3 {
                    let idx = args[1] as usize;
                    self.pram.lock().unwrap()[idx] = args[2];
                    if self.trace.is_enabled(TraceSubsystem::PMU, TraceLevel::Info) {
                        self.trace.record(
                            now,
                            None,
                            TraceSubsystem::PMU,
                            TraceLevel::Info,
                            TraceKind::Text(format!("Cuda PRAM[{idx:#04X}] <- {:#04X}", args[2])),
                        );
                    }
                }
                self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
            }
            CMD_POWERDOWN => {
                if self.trace.is_enabled(TraceSubsystem::PMU, TraceLevel::Info) {
                    self.trace.record(
                        now,
                        None,
                        TraceSubsystem::PMU,
                        TraceLevel::Info,
                        TraceKind::Text("Cuda power-off requested".to_string()),
                    );
                }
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
                if self.trace.is_enabled(TraceSubsystem::PMU, TraceLevel::Info) {
                    self.trace.record(
                        now,
                        None,
                        TraceSubsystem::PMU,
                        TraceLevel::Info,
                        TraceKind::Text("Cuda system hard reset requested".to_string()),
                    );
                }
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
                    self.last_one_sec_sent = if (mode & 0x03) != 0 {
                        Some(now.as_nanos() / ONE_SEC_NS)
                    } else {
                        None
                    };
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
                let ok = if is_read {
                    let mut byte = [0u8; 1];
                    if self.i2c_bus.read(addr7, &mut byte) {
                        self.i2c_stream_addr7 = Some(addr7);
                        self.out_buf
                            .extend_from_slice(&[PKT_CUDA, 0x00, cmd, byte[0]]);
                        true
                    } else {
                        self.out_buf
                            .extend_from_slice(&[PKT_ERROR, ERR_IIC_NACK, PKT_CUDA, cmd]);
                        false
                    }
                } else if self.i2c_bus.write(addr7, &args[1..]) {
                    self.out_buf.extend_from_slice(&[PKT_CUDA, 0x00, cmd]);
                    true
                } else {
                    self.out_buf
                        .extend_from_slice(&[PKT_ERROR, ERR_IIC_NACK, PKT_CUDA, cmd]);
                    false
                };
                if self
                    .trace
                    .is_enabled(TraceSubsystem::PMU, TraceLevel::Debug)
                {
                    self.trace.record(
                        now,
                        None,
                        TraceSubsystem::PMU,
                        TraceLevel::Debug,
                        TraceKind::Text(format!(
                            "Cuda IIC {} addr7={addr7:#04X} (8b={addr_8bit:#04X}) len={} -> {}",
                            if is_read { "R" } else { "W" },
                            args.len().saturating_sub(1),
                            if ok { "ACK" } else { "NACK" }
                        )),
                    );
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
                if self
                    .trace
                    .is_enabled(TraceSubsystem::PMU, TraceLevel::Debug)
                {
                    self.trace.record(
                        now,
                        None,
                        TraceSubsystem::PMU,
                        TraceLevel::Debug,
                        TraceKind::Text(format!(
                            "Cuda I2C combined addr={read_addr7:#04X} sub={subaddr:#04X} -> {}",
                            if ok {
                                format!("{:#04X}", byte[0])
                            } else {
                                "NACK".to_string()
                            }
                        )),
                    );
                }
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
                if self.trace.is_enabled(TraceSubsystem::PMU, TraceLevel::Warn) {
                    self.trace.record(
                        now,
                        None,
                        TraceSubsystem::PMU,
                        TraceLevel::Warn,
                        TraceKind::Text(format!("Cuda unknown cmd={cmd:#04X} args={args:02X?}")),
                    );
                }
                self.out_buf
                    .extend_from_slice(&[PKT_ERROR, ERR_UNKNOWN_CMD, PKT_CUDA, cmd]);
            }
        }
        if !matches!(cmd, CMD_GET_SET_IIC | CMD_COMBINED_FORMAT_IIC)
            && self
                .trace
                .is_enabled(TraceSubsystem::PMU, TraceLevel::Debug)
        {
            self.trace.record(
                now,
                None,
                TraceSubsystem::PMU,
                TraceLevel::Debug,
                TraceKind::Text(format!(
                    "Cuda cmd={cmd:#04X} args={args:02X?} -> {:02X?}",
                    self.out_buf
                )),
            );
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
        match self.autopoll_at {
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
        let pram = *self.pram.lock().unwrap();
        writer.write_bytes(&pram)?;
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
        self.i2c_bus.save_state(writer)?;
        let adb = self.adb_bus.lock().unwrap();
        writer.write_u32(adb.snapshot_version())?;
        adb.save_state(writer)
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
        self.autopoll_at = if reader.read_bool()? {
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
        self.pram.lock().unwrap().copy_from_slice(&pram);
        self.autopoll = reader.read_bool()?;
        self.auto_rate = reader.read_u8()?;
        self.device_list = reader.read_u16()?;
        self.file_server_flag = reader.read_u8()?;
        self.one_second_mode = reader.read_u8()?;
        self.last_one_sec_sent = None;
        self.power_messages = reader.read_u8()?;
        self.i2c_stream_addr7 = if reader.read_bool()? {
            Some(reader.read_u8()?)
        } else {
            None
        };
        self.i2c_bus
            .load_state(self.i2c_bus.snapshot_version(), reader)?;
        let adb_ver = reader.read_u32()?;
        self.adb_bus.lock().unwrap().load_state(adb_ver, reader)?;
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
        Self::with_buses(
            irq_sink,
            irq_id,
            power_sink,
            initial_rtc_mac_secs,
            i2c_bus,
            Arc::new(Mutex::new(AdbBus::new())),
            None,
        )
    }

    pub fn with_buses(
        irq_sink: Option<Arc<dyn IrqSink>>,
        irq_id: IrqId,
        power_sink: Option<Arc<dyn PowerSink>>,
        initial_rtc_mac_secs: u32,
        i2c_bus: I2cBus,
        adb_bus: Arc<Mutex<AdbBus>>,
        initial_pram: Option<&[u8]>,
    ) -> Self {
        let mut via = Via6522::new(irq_sink, irq_id);
        let mut cuda = Cuda::with_buses(
            initial_rtc_mac_secs,
            power_sink,
            i2c_bus,
            adb_bus,
            initial_pram,
        );
        cuda.reset(&mut via);
        Self { via, cuda }
    }

    pub fn adb_bus(&self) -> &Arc<Mutex<AdbBus>> {
        self.cuda.adb_bus()
    }

    pub fn pram_handle(&self) -> Arc<Mutex<[u8; PRAM_SIZE]>> {
        self.cuda.pram_handle()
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

    pub fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        self.cuda.set_trace(trace);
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
        match (self.via.next_deadline(now), self.cuda.next_deadline(now)) {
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
            vec![PKT_ADB, ADB_STATUS_TIMEOUT, 0x2C]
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

    fn receive_unsolicited_packet(vc: &mut ViaCuda, now: &mut VirtTime) -> Vec<u8> {
        vc.write_reg(reg::ACR, 0x0C, *now);
        assert_ne!(vc.read_reg(reg::IFR, *now) & irq_bit::SR, 0);
        let _ = vc.read_reg(reg::SR, *now);
        assert_eq!(vc.read_reg(reg::ORB, *now) & (1 << TREQ_BIT_INDEX), 0);

        let mut rx = Vec::new();
        let mut tack = BIT_TACK;
        vc.write_reg(reg::ORB, tack, *now);
        loop {
            *now = vc
                .next_deadline(*now)
                .expect("unsolicited rx byte deadline");
            vc.tick(*now);
            assert_ne!(vc.read_reg(reg::IFR, *now) & irq_bit::SR, 0);
            rx.push(vc.read_reg(reg::SR, *now));
            if (vc.read_reg(reg::ORB, *now) & (1 << TREQ_BIT_INDEX)) != 0 {
                break;
            }
            tack ^= BIT_TACK;
            vc.write_reg(reg::ORB, tack, *now);
        }

        vc.write_reg(reg::ORB, BIT_TIP | BIT_TACK, *now);
        *now = vc
            .next_deadline(*now)
            .expect("unsolicited trailing deadline");
        vc.tick(*now);
        assert_ne!(vc.read_reg(reg::IFR, *now) & irq_bit::SR, 0);
        let _ = vc.read_reg(reg::SR, *now);
        rx
    }

    #[test]
    fn cuda_adb_explicit_commands_and_event_driven_autopoll_work() {
        use crate::adb::keyboard::AdbKeyboard;
        use crate::adb::mouse::AdbMouse;
        use crate::input::{HostInputEvent, HostKey};

        let pic = Arc::new(HeathrowIrq::new());
        let adb_bus = Arc::new(Mutex::new(AdbBus::new()));
        {
            let mut bus = adb_bus.lock().unwrap();
            bus.attach(Box::new(AdbKeyboard::new()));
            bus.attach(Box::new(AdbMouse::new()));
        }

        let mut vc = ViaCuda::with_buses(
            Some(pic),
            line::VIA_CUDA,
            None,
            DEFAULT_RTC_MAC_SECS,
            I2cBus::new(),
            Arc::clone(&adb_bus),
            Some(&[0x5A, 0xA5]),
        );
        let mut now = VirtTime::ZERO;
        init_via_cuda(&mut vc, now);

        // Initial PRAM bytes loaded and visible via shared handle.
        assert_eq!(vc.pram_handle().lock().unwrap()[0], 0x5A);
        assert_eq!(vc.pram_handle().lock().unwrap()[1], 0xA5);

        // Explicit ADB Talk Register 3 to keyboard (addr 2 -> 0x2F).
        let reply = exchange_packet(&mut vc, &[PKT_ADB, 0x2F], &mut now);
        assert_eq!(reply.len(), 5);
        assert_eq!(&reply[0..3], &[PKT_ADB, 0x00, 0x2F]);
        assert_eq!(reply[4], 0x02);

        // Explicit ADB Talk Register 3 to an unpopulated address (addr 4 -> 0x4F) must report
        // timeout flag 0x02 so OS probe loops (such as Mac OS X IOADBController) mark the slot free.
        let empty = exchange_packet(&mut vc, &[PKT_ADB, 0x4F], &mut now);
        assert_eq!(empty, vec![PKT_ADB, ADB_STATUS_TIMEOUT, 0x4F]);

        // Enable autopoll: when no input is queued, no autopoll deadline is armed.
        assert_eq!(
            exchange_packet(&mut vc, &[PKT_CUDA, CMD_AUTOPOLL, 0x01], &mut now),
            vec![PKT_CUDA, 0x00, CMD_AUTOPOLL]
        );
        assert_eq!(vc.next_deadline(now), None);

        // Inject a host key press and tick: event-driven autopoll arms at `now + 11 ms`.
        assert!(adb_bus.lock().unwrap().inject_input(HostInputEvent::Key {
            key: HostKey::A,
            pressed: true,
        }));
        vc.tick(now);
        let ap_at = vc.next_deadline(now).expect("autopoll deadline armed");
        assert_eq!(ap_at.as_nanos() - now.as_nanos(), 11_000_000);

        // Fire autopoll -> arms NotifyResponseReady (+50 us) -> unsolicited packet arrives.
        now = ap_at;
        vc.tick(now);
        now = vc.next_deadline(now).expect("response ready deadline");
        vc.tick(now);
        let unsolicited = receive_unsolicited_packet(&mut vc, &mut now);
        assert_eq!(
            unsolicited,
            vec![PKT_ADB, ADB_STATUS_AUTOPOLL, 0x2C, 0x00, 0xFF]
        );

        // Once the queue is drained, autopoll returns to zero-overhead idle.
        assert_eq!(vc.next_deadline(now), None);
    }

    #[test]
    fn cuda_tack_abort_handshake_recovers_from_pending_response() {
        let pic = Arc::new(HeathrowIrq::new());
        let mut vc = ViaCuda::new(Some(pic), line::VIA_CUDA, None, DEFAULT_RTC_MAC_SECS);
        let mut now = VirtTime::ZERO;
        init_via_cuda(&mut vc, now);

        // Send a GET_TIME packet and let Cuda enter ResponseReady with TREQ# low.
        vc.write_reg(reg::ACR, 0x1C, now);
        vc.write_reg(reg::SR, PKT_CUDA, now);
        vc.write_reg(reg::ORB, BIT_TACK, now);
        now = vc.next_deadline(now).expect("first tx byte deadline");
        vc.tick(now);
        vc.write_reg(reg::SR, CMD_GET_TIME, now);
        vc.write_reg(reg::ORB, 0, now);
        now = vc.next_deadline(now).expect("second tx byte deadline");
        vc.tick(now);
        vc.write_reg(reg::ACR, 0x0C, now);
        vc.write_reg(reg::ORB, BIT_TIP | BIT_TACK, now);
        now = vc.next_deadline(now).expect("response ready deadline");
        vc.tick(now);
        let _ = vc.read_reg(reg::SR, now);
        assert_eq!(vc.read_reg(reg::ORB, now) & (1 << TREQ_BIT_INDEX), 0);

        // Abort the unread response by toggling TACK 1->0->1 while TIP# stays high.
        vc.write_reg(reg::ORB, BIT_TIP, now);
        now = vc.next_deadline(now).expect("abort low deadline");
        vc.tick(now);
        assert_ne!(vc.read_reg(reg::IFR, now) & irq_bit::SR, 0);
        let _ = vc.read_reg(reg::SR, now);
        assert_eq!(vc.read_reg(reg::ORB, now) & (1 << TREQ_BIT_INDEX), 0);

        vc.write_reg(reg::ORB, BIT_TIP | BIT_TACK, now);
        now = vc.next_deadline(now).expect("abort high deadline");
        vc.tick(now);
        assert_ne!(vc.read_reg(reg::IFR, now) & irq_bit::SR, 0);
        let _ = vc.read_reg(reg::SR, now);
        assert_ne!(vc.read_reg(reg::ORB, now) & (1 << TREQ_BIT_INDEX), 0);

        // Subsequent normal packet exchange succeeds cleanly from Idle.
        let reply = exchange_packet(&mut vc, &[PKT_CUDA, CMD_GET_TIME], &mut now);
        assert_eq!(reply.len(), 7);
        assert_eq!(&reply[0..3], &[PKT_CUDA, 0x00, CMD_GET_TIME]);
    }

    #[test]
    fn cuda_one_second_mode_emits_time_and_timer_packets() {
        let pic = Arc::new(HeathrowIrq::new());
        let mut vc = ViaCuda::new(Some(pic), line::VIA_CUDA, None, DEFAULT_RTC_MAC_SECS);
        let mut now = VirtTime::from_nanos(250_000_000);
        init_via_cuda(&mut vc, now);

        // Mode 3: 1 Hz unsolicited time packets carrying the 4-byte Macintosh-epoch RTC.
        assert_eq!(
            exchange_packet(
                &mut vc,
                &[PKT_CUDA, CMD_SET_ONE_SECOND_MODE, 0x03],
                &mut now
            ),
            vec![PKT_CUDA, 0x00, CMD_SET_ONE_SECOND_MODE]
        );
        let tick1 = vc.next_deadline(now).expect("first 1 Hz deadline");
        assert_eq!(tick1, VirtTime::from_nanos(ONE_SEC_NS));
        now = tick1;
        vc.tick(now);
        now = vc.next_deadline(now).expect("response ready deadline");
        vc.tick(now);
        let expected = (DEFAULT_RTC_MAC_SECS + 1).to_be_bytes();
        assert_eq!(
            receive_unsolicited_packet(&mut vc, &mut now),
            vec![
                PKT_CUDA,
                0x00,
                CMD_GET_TIME,
                expected[0],
                expected[1],
                expected[2],
                expected[3],
            ]
        );

        // Mode 1: 1 Hz timer-only packets without time payload.
        assert_eq!(
            exchange_packet(
                &mut vc,
                &[PKT_CUDA, CMD_SET_ONE_SECOND_MODE, 0x01],
                &mut now
            ),
            vec![PKT_CUDA, 0x00, CMD_SET_ONE_SECOND_MODE]
        );
        let tick2 = vc.next_deadline(now).expect("second 1 Hz deadline");
        assert_eq!(tick2, VirtTime::from_nanos(2 * ONE_SEC_NS));
        now = tick2;
        vc.tick(now);
        now = vc.next_deadline(now).expect("response ready deadline");
        vc.tick(now);
        assert_eq!(
            receive_unsolicited_packet(&mut vc, &mut now),
            vec![PKT_TIMER, 0x00, 0x00]
        );

        // Mode 0: disables periodic 1 Hz deadlines cleanly.
        assert_eq!(
            exchange_packet(
                &mut vc,
                &[PKT_CUDA, CMD_SET_ONE_SECOND_MODE, 0x00],
                &mut now
            ),
            vec![PKT_CUDA, 0x00, CMD_SET_ONE_SECOND_MODE]
        );
        assert_eq!(vc.next_deadline(now), None);
    }
}
