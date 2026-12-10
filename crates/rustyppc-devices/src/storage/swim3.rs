//! Apple SWIM3 (`Super Woz Integrated Machine 3`) 1.44 MB MFM floppy disk controller.
//!
//! Exposed inside Apple Heathrow at `BAR0 + 0x15000..=0x15FFF` with 16-byte register stride,
//! device interrupt `IRQ 19`, and `DBDMA` channel 1 (`BAR0 + 0x08100`, `IRQ 1`).
//!
//! # Unimplemented Hardware Scope
//!
//! - **GCR / 400 KB / 800 KB flux formats**: Only standard 1.44 MB high-density MFM geometry
//!   (`80` tracks x `2` heads x `18` sectors x `512` bytes = `1_474_560` bytes) is modeled;
//!   raw GCR bitcell/flux timing and legacy single-sided or 800 KB drives are not implemented.
//! - **Second drive (`DRIVE2_ENABLE`)**: Gossamer provides a single internal `SuperDrive`; probing
//!   drive 2 reports no drive attached.
//! - **Sub-sector rotational timing and CRC injection**: Sector headers and payloads succeed
//!   deterministically on valid 1.44 MB media rather than simulating platter angle or flux errors.

use std::sync::Arc;

use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::dma::dbdma::{DbdmaStreamResult, DbdmaTarget};
use crate::storage::{BlockBackend, BlockError};

/// Standard sector payload size in bytes for 1.44 MB MFM floppy disks.
pub const FLOPPY_SECTOR_SIZE: usize = 512;

/// Number of cylinders (tracks per side) on a standard 1.44 MB MFM floppy disk.
pub const FLOPPY_TRACKS: u8 = 80;

/// Number of heads (sides) on a double-sided 1.44 MB MFM floppy disk.
pub const FLOPPY_HEADS: u8 = 2;

/// Number of sectors per track on a standard 1.44 MB MFM floppy disk.
pub const FLOPPY_SECTORS_PER_TRACK: u8 = 18;

/// Exact byte capacity of a standard 1.44 MB MFM raw floppy image (`80 * 2 * 18 * 512`).
pub const FLOPPY_HD_SIZE_BYTES: u64 =
    FLOPPY_TRACKS as u64 * FLOPPY_HEADS as u64 * FLOPPY_SECTORS_PER_TRACK as u64 * 512;

/// Virtual-time step duration per cylinder during hardware `DO_SEEK` (`50 us`).
const STEP_TIME_NS: u64 = 50_000;

/// Virtual-time delay before a sector header scan reports `SEEN_SECTOR` (`80 us`).
const SCAN_TIME_NS: u64 = 80_000;

/// Virtual-time delay for a non-DMA track format completion (`200 us`).
const FORMAT_TIME_NS: u64 = 200_000;

/// Virtual-time delay before Heathrow executes SWIM3 DBDMA channel 1 (`20 us`).
pub const SWIM3_DMA_LATENCY_NS: u64 = 20_000;

/// Standard MFM format fill byte written to freshly formatted sectors.
const MFM_FORMAT_FILL: u8 = 0xF6;

/// MFM sector size code (`N = 2` -> `128 << 2 = 512` bytes) reported in `fmt` (`+0xC0` read).
const MFM_SECTOR_SIZE_CODE: u8 = 0x02;

/// SWIM3 MFM write-stream Data Address Mark + data-field start escape sequence.
const SWIM3_MFM_DATA_MARK: [u8; 10] = [0x99, 0xA1, 0x99, 0xA1, 0x99, 0xA1, 0x99, 0xFB, 0x99, 0x0F];

/// SWIM3 register indices (`BAR0 + 0x15000 + (index << 4)`).
pub mod reg {
    pub const DATA: u8 = 0x0;
    pub const TIMER: u8 = 0x1;
    pub const ERROR: u8 = 0x2;
    pub const MODE: u8 = 0x3;
    pub const SELECT: u8 = 0x4;
    pub const SETUP: u8 = 0x5;
    /// Write: clear bits in `control` (`control_bic`). Read: current `control`.
    pub const CONTROL_BIC: u8 = 0x6;
    /// Write: set bits in `control` (`control_bis`). Read: `status` / handshake.
    pub const CONTROL_BIS: u8 = 0x7;
    /// Read-and-clear interrupt status flags.
    pub const INTR: u8 = 0x8;
    pub const NSEEK: u8 = 0x9;
    pub const CTRACK: u8 = 0xA;
    pub const CSECT: u8 = 0xB;
    /// Write: MFM `gap3` length. Read: last seen sector header format / size code (`fmt`).
    pub const GAP3: u8 = 0xC;
    pub const SECTOR: u8 = 0xD;
    pub const NSECT: u8 = 0xE;
    pub const INTR_ENABLE: u8 = 0xF;
}

/// Bit definitions for the `select` (`+0x40`) register.
pub mod select {
    pub const CA_MASK: u8 = 0x07;
    pub const LSTRB: u8 = 0x08;
}

/// Bit definitions for the `setup` (`+0x50`) register.
pub mod setup {
    pub const SW_RESET: u8 = 0x80;
    pub const GCR_WRITE: u8 = 0x40;
    pub const IBM_DRIVE: u8 = 0x20;
    pub const TEST_MODE: u8 = 0x10;
    pub const FCLK_DIV2: u8 = 0x08;
    pub const GCR: u8 = 0x04;
    pub const COPY_PROT: u8 = 0x02;
    pub const INV_WDATA: u8 = 0x01;
}

/// Bit definitions for the `control` (`+0x60` read/clear, `+0x70` set) register.
pub mod control {
    pub const DO_SEEK: u8 = 0x80;
    pub const FORMAT: u8 = 0x40;
    /// Fourth drive-address bit (`HDSEL`) and head selector (`0` = head 0, `1` = head 1).
    pub const SELECT: u8 = 0x20;
    pub const WRITE_SECTORS: u8 = 0x10;
    pub const DO_ACTION: u8 = 0x08;
    pub const DRIVE2_ENABLE: u8 = 0x04;
    pub const DRIVE_ENABLE: u8 = 0x02;
    pub const INTR_ENABLE: u8 = 0x01;
}

/// Bit definitions for the `status` (`+0x70` read) register.
pub mod status {
    pub const FIFO_1BYTE: u8 = 0x80;
    pub const FIFO_2BYTE: u8 = 0x40;
    pub const ERROR: u8 = 0x20;
    /// Active-low sense input bit for the currently addressed drive status line.
    pub const DATA: u8 = 0x08;
    pub const RDDATA: u8 = 0x04;
    pub const INTR_PENDING: u8 = 0x02;
    pub const MARK_BYTE: u8 = 0x01;
}

/// Bit definitions for `intr` (`+0x80`) and `intr_enable` (`+0xF0`).
pub mod intr {
    pub const ERROR_INTR: u8 = 0x20;
    pub const DATA_CHANGED: u8 = 0x10;
    pub const TRANSFER_DONE: u8 = 0x08;
    pub const SEEN_SECTOR: u8 = 0x04;
    pub const SEEK_DONE: u8 = 0x02;
    pub const TIMER_DONE: u8 = 0x01;
    pub const ALL: u8 = 0x3F;
}

/// Bit definitions for the `error` (`+0x20`, read-and-clear) register.
pub mod error {
    pub const OVERRUN: u8 = 0x01;
    pub const UNDERRUN: u8 = 0x02;
    pub const HEADER_CRC: u8 = 0x04;
    pub const DATA_CRC: u8 = 0x08;
    pub const WRITE_PROT: u8 = 0x10;
    pub const NO_SECTOR: u8 = 0x20;
}

/// Four-bit `(HDSEL << 3) | (CA2:CA0)` drive command and sense indices.
pub mod drive_cmd {
    pub const SEEK_POSITIVE: u8 = 0;
    pub const STEP: u8 = 1;
    pub const MOTOR_ON: u8 = 2;
    pub const RELAX: u8 = 3;
    pub const SEEK_NEGATIVE: u8 = 4;
    pub const MOTOR_OFF: u8 = 6;
    pub const EJECT: u8 = 7;
    pub const SETMFM: u8 = 9;
    pub const SETGCR: u8 = 13;
}

/// Four-bit `(HDSEL << 3) | (CA2:CA0)` active-low drive sense indices.
pub mod sense {
    pub const STEP_DIR: u8 = 0;
    pub const STEPPING: u8 = 1;
    pub const MOTOR_ON: u8 = 2;
    pub const RELAX: u8 = 3;
    pub const READ_DATA_0: u8 = 4;
    /// Active-low 800 KB / 1 MB drive flag (`0` = 800 KB drive, `1` = 1.44 MB / 2 MB `SuperDrive`).
    pub const ONEMEG_DRIVE: u8 = 5;
    pub const SINGLE_SIDED: u8 = 6;
    pub const DRIVE_PRESENT: u8 = 7;
    pub const DISK_IN: u8 = 8;
    pub const WRITE_PROT: u8 = 9;
    pub const TRACK_ZERO: u8 = 10;
    pub const TACHO: u8 = 11;
    pub const READ_DATA_1: u8 = 12;
    pub const MFM_MODE: u8 = 13;
    pub const READY: u8 = 14;
    pub const TWOMEG_MEDIA: u8 = 15;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TransferMode {
    Idle,
    Read,
    Write,
    Format,
}

/// Apple SWIM3 floppy controller paired with an internal 1.44 MB `SuperDrive`.
pub struct Swim3 {
    irq_line: IrqId,
    irq: Arc<dyn IrqSink>,
    trace: Arc<dyn TraceSink>,
    media: Option<Box<dyn BlockBackend>>,

    // Controller registers
    data: u8,
    error: u8,
    mode_param: u8,
    select: u8,
    setup: u8,
    control: u8,
    intr: u8,
    intr_enable: u8,
    nseek: u8,
    ctrack: u8,
    csect: u8,
    gap3: u8,
    fmt_byte: u8,
    sector: u8,
    nsect: u8,

    // Drive mechanism state
    track: u8,
    rot_sector: u8,
    step_dir: i8,
    motor_on: bool,
    mfm_mode: bool,
    guest_ejected: bool,

    // Pending virtual-time events
    timer_deadline: Option<VirtTime>,
    seek_deadline: Option<VirtTime>,
    seek_target_track: u8,
    scan_deadline: Option<VirtTime>,
    format_deadline: Option<VirtTime>,

    // Active DBDMA sector streaming state
    transfer_mode: TransferMode,
    active_sector: u8,
    sector_buf: [u8; FLOPPY_SECTOR_SIZE],
    sector_pos: usize,
    sector_len: usize,
    formatted_current_action: bool,

    // Telemetry
    io_ops: u64,
    irq_asserted: bool,
}

impl Swim3 {
    /// Creates a SWIM3 controller wired to `irq_line`, optional initial `media`, and `trace`.
    pub fn new(
        media: Option<Box<dyn BlockBackend>>,
        irq_line: IrqId,
        irq: Arc<dyn IrqSink>,
        trace: Arc<dyn TraceSink>,
    ) -> Self {
        Self {
            irq_line,
            irq,
            trace,
            media,
            data: 0,
            error: 0,
            mode_param: 0,
            select: drive_cmd::RELAX,
            setup: 0,
            control: 0,
            intr: 0,
            intr_enable: 0,
            nseek: 0,
            ctrack: 0,
            csect: 1,
            gap3: 0,
            fmt_byte: MFM_SECTOR_SIZE_CODE,
            sector: 1,
            nsect: 0,
            track: 0,
            rot_sector: 1,
            step_dir: 1,
            motor_on: false,
            mfm_mode: true,
            guest_ejected: false,
            timer_deadline: None,
            seek_deadline: None,
            seek_target_track: 0,
            scan_deadline: None,
            format_deadline: None,
            transfer_mode: TransferMode::Idle,
            active_sector: 1,
            sector_buf: [0; FLOPPY_SECTOR_SIZE],
            sector_pos: 0,
            sector_len: 0,
            formatted_current_action: false,
            io_ops: 0,
            irq_asserted: false,
        }
    }

    /// Resets controller registers and drive mechanics while retaining any inserted medium.
    pub fn reset(&mut self) {
        self.soft_reset();
        self.setup = 0;
        self.mode_param = 0;
        self.select = drive_cmd::RELAX;
        self.intr_enable = 0;
        self.track = 0;
        self.rot_sector = 1;
        self.ctrack = 0;
        self.csect = 1;
        self.gap3 = 0;
        self.fmt_byte = MFM_SECTOR_SIZE_CODE;
        self.sector = 1;
        self.step_dir = 1;
        self.motor_on = false;
        self.mfm_mode = true;
        self.guest_ejected = false;
        self.refresh_irq();
    }

    fn soft_reset(&mut self) {
        self.data = 0;
        self.error = 0;
        self.control = 0;
        self.intr = 0;
        self.nseek = 0;
        self.nsect = 0;
        self.timer_deadline = None;
        self.seek_deadline = None;
        self.scan_deadline = None;
        self.format_deadline = None;
        self.cancel_transfer();
        self.refresh_irq();
    }

    fn cancel_transfer(&mut self) {
        self.transfer_mode = TransferMode::Idle;
        self.sector_pos = 0;
        self.sector_len = 0;
        self.formatted_current_action = false;
    }

    /// Inserts or replaces the floppy disk image and notifies the guest via `DATA_CHANGED`.
    pub fn insert_media(&mut self, backend: Box<dyn BlockBackend>, now: VirtTime) {
        self.media = Some(backend);
        self.guest_ejected = false;
        self.rot_sector = 1;
        self.fmt_byte = MFM_SECTOR_SIZE_CODE;
        self.intr |= intr::DATA_CHANGED;
        self.refresh_irq();
        self.log_debug(now, "SWIM3 floppy inserted");
    }

    /// Ejects any inserted floppy disk image from the host side and latches `DATA_CHANGED`.
    pub fn eject_media(&mut self, now: VirtTime) {
        if self.media.is_some() {
            if let Some(mut media) = self.media.take() {
                let _ = media.flush();
            }
            self.cancel_transfer();
            self.intr |= intr::DATA_CHANGED;
            self.refresh_irq();
            self.log_debug(now, "SWIM3 floppy ejected by host");
        }
        self.guest_ejected = false;
    }

    /// Returns `true` if a floppy image is currently loaded in the drive.
    pub fn has_media(&self) -> bool {
        self.media.is_some()
    }

    /// Consumes and returns whether the guest issued a software `EJECT` strobe.
    pub fn take_guest_ejected(&mut self) -> bool {
        std::mem::take(&mut self.guest_ejected)
    }

    /// Cumulative completed floppy sector operations for UI LED activity telemetry.
    pub fn io_ops(&self) -> u64 {
        self.io_ops
    }

    /// Returns `true` when SWIM3 is ready to stream data over `DBDMA` channel 1.
    pub fn is_dma_ready(&self) -> bool {
        if (self.control & control::DO_ACTION) == 0 || self.media.is_none() {
            return false;
        }
        match self.transfer_mode {
            TransferMode::Read | TransferMode::Write => {
                self.nsect > 0 || self.sector_pos < self.sector_len
            }
            TransferMode::Format => !self.formatted_current_action,
            TransferMode::Idle => false,
        }
    }

    fn current_head(&self) -> u8 {
        u8::from((self.control & control::SELECT) != 0)
    }

    fn current_drive_addr(&self) -> u8 {
        ((self.current_head() & 1) << 3) | (self.select & select::CA_MASK)
    }

    fn refresh_irq(&mut self) {
        let pending = (self.control & control::INTR_ENABLE) != 0
            && (self.intr & self.intr_enable & intr::ALL) != 0;
        if pending != self.irq_asserted {
            self.irq_asserted = pending;
            self.irq.set_level(self.irq_line, pending);
        }
    }

    fn log_debug(&self, now: VirtTime, msg: impl Into<String>) {
        if self
            .trace
            .is_enabled(TraceSubsystem::STORAGE, TraceLevel::Debug)
        {
            self.trace.record(
                now,
                None,
                TraceSubsystem::STORAGE,
                TraceLevel::Debug,
                TraceKind::Text(msg.into()),
            );
        }
    }

    /// Advances SWIM3 internal timers, hardware seeks, and sector scans to `now`.
    pub fn tick(&mut self, now: VirtTime) {
        if let Some(deadline) = self.timer_deadline
            && now >= deadline
        {
            self.timer_deadline = None;
            self.intr |= intr::TIMER_DONE;
        }

        if let Some(deadline) = self.seek_deadline
            && now >= deadline
        {
            self.seek_deadline = None;
            self.track = self.seek_target_track;
            self.nseek = 0;
            self.intr |= intr::SEEK_DONE;
            self.log_debug(now, format!("SWIM3 seek complete -> track {}", self.track));
        }

        if let Some(deadline) = self.scan_deadline
            && now >= deadline
        {
            self.scan_deadline = None;
            if (self.control & control::DO_ACTION) != 0 && self.media.is_some() {
                let head = self.current_head();
                let sec = self.rot_sector.clamp(1, FLOPPY_SECTORS_PER_TRACK);
                self.rot_sector = if sec >= FLOPPY_SECTORS_PER_TRACK {
                    1
                } else {
                    sec + 1
                };
                self.ctrack = (head << 7) | (self.track & 0x7F);
                self.csect = sec;
                self.fmt_byte = MFM_SECTOR_SIZE_CODE;
                self.intr |= intr::SEEN_SECTOR;
            }
        }

        if let Some(deadline) = self.format_deadline
            && now >= deadline
        {
            self.format_deadline = None;
            if (self.control & (control::DO_ACTION | control::FORMAT))
                == (control::DO_ACTION | control::FORMAT)
                && !self.formatted_current_action
            {
                self.format_current_track(now);
            }
        }

        self.refresh_irq();
    }

    /// Returns the earliest pending SWIM3 virtual-time event deadline.
    pub fn next_deadline(&self, _now: VirtTime) -> Option<VirtTime> {
        [
            self.timer_deadline,
            self.seek_deadline,
            self.scan_deadline,
            self.format_deadline,
        ]
        .into_iter()
        .flatten()
        .min()
    }

    /// Reads a SWIM3 byte register at `offset` relative to `BAR0 + 0x15000`.
    pub fn read(&mut self, offset: u64, now: VirtTime) -> u8 {
        self.tick(now);
        let reg_idx = ((offset >> 4) & 0x0F) as u8;
        match reg_idx {
            reg::DATA => self.data,
            reg::TIMER => match self.timer_deadline {
                Some(dl) if dl > now => {
                    let rem_ns = dl.as_nanos().saturating_sub(now.as_nanos());
                    rem_ns.div_ceil(1_000).min(255) as u8
                }
                _ => 0,
            },
            reg::ERROR => {
                let val = self.error;
                self.error = 0;
                val
            }
            reg::MODE => self.mode_param,
            reg::SELECT => self.select,
            reg::SETUP => self.setup,
            reg::CONTROL_BIC => self.control,
            reg::CONTROL_BIS => self.compose_status(now),
            reg::INTR => {
                let val = self.intr;
                self.intr = 0;
                self.refresh_irq();
                val
            }
            reg::NSEEK => match self.seek_deadline {
                Some(dl) if dl > now => {
                    let rem_ns = dl.as_nanos().saturating_sub(now.as_nanos());
                    rem_ns.div_ceil(STEP_TIME_NS).clamp(1, 255) as u8
                }
                _ => self.nseek,
            },
            reg::CTRACK => self.ctrack,
            reg::CSECT => self.csect,
            reg::GAP3 => self.fmt_byte,
            reg::SECTOR => self.sector,
            reg::NSECT => self.nsect,
            reg::INTR_ENABLE => self.intr_enable,
            _ => 0,
        }
    }

    /// Writes a SWIM3 byte register at `offset` relative to `BAR0 + 0x15000`.
    pub fn write(&mut self, offset: u64, value: u8, now: VirtTime) {
        self.tick(now);
        let reg_idx = ((offset >> 4) & 0x0F) as u8;
        match reg_idx {
            reg::DATA => self.data = value,
            reg::TIMER => {
                if value == 0 {
                    self.timer_deadline = None;
                } else {
                    self.timer_deadline = Some(now.saturating_add(u64::from(value) * 1_000));
                }
            }
            reg::ERROR => {
                self.error &= !value;
            }
            reg::MODE => self.mode_param = value,
            reg::SELECT => {
                let prev = self.select;
                self.select = value & 0x0F;
                if (prev & select::LSTRB) == 0 && (self.select & select::LSTRB) != 0 {
                    self.execute_strobe(now);
                }
            }
            reg::SETUP => {
                self.setup = value;
                if (value & setup::SW_RESET) != 0 {
                    self.log_debug(now, "SWIM3 software reset");
                    self.soft_reset();
                }
            }
            reg::CONTROL_BIC => {
                let prev = self.control;
                self.control &= !value;
                if (prev & control::DO_SEEK) != 0
                    && (self.control & control::DO_SEEK) == 0
                    && let Some(dl) = self.seek_deadline.take()
                    && now >= dl
                {
                    self.track = self.seek_target_track;
                    self.nseek = 0;
                }
                if (prev & control::DO_ACTION) != 0 && (self.control & control::DO_ACTION) == 0 {
                    self.scan_deadline = None;
                    self.format_deadline = None;
                    self.cancel_transfer();
                }
                self.refresh_irq();
            }
            reg::CONTROL_BIS => {
                let prev = self.control;
                self.control |= value;
                if (prev & control::DO_SEEK) == 0 && (self.control & control::DO_SEEK) != 0 {
                    self.start_seek(now);
                }
                if (prev & control::DO_ACTION) == 0 && (self.control & control::DO_ACTION) != 0 {
                    self.start_action(now);
                }
                self.refresh_irq();
            }
            reg::INTR => {
                self.intr &= !value;
                self.refresh_irq();
            }
            reg::NSEEK => self.nseek = value,
            reg::CTRACK => self.ctrack = value,
            reg::CSECT => self.csect = value,
            reg::GAP3 => self.gap3 = value,
            reg::SECTOR => self.sector = value,
            reg::NSECT => self.nsect = value,
            reg::INTR_ENABLE => {
                self.intr_enable = value & intr::ALL;
                self.refresh_irq();
            }
            _ => {}
        }
    }

    fn compose_status(&self, now: VirtTime) -> u8 {
        let mut st = 0u8;
        if self.error != 0 {
            st |= status::ERROR;
        }
        // On Apple's 20-pin floppy interface, drive sense and RD share the same wire:
        // Open Firmware and Linux read `DATA` (bit 3) while Classic Mac OS `.Sony` reads
        // `RDDATA` (bit 2) when probing drive ID and status lines.
        if self.sense_high(now) {
            st |= status::DATA | status::RDDATA;
        }
        if (self.intr & self.intr_enable & intr::ALL) != 0 {
            st |= status::INTR_PENDING;
        }
        st
    }

    /// Evaluates the active-low `SuperDrive` sense line (`true` = logic high / deasserted).
    fn sense_high(&self, now: VirtTime) -> bool {
        if (self.control & control::DRIVE_ENABLE) == 0 {
            return true;
        }
        match self.current_drive_addr() {
            sense::STEP_DIR => self.step_dir < 0,
            sense::STEPPING => self.seek_deadline.is_none(),
            sense::MOTOR_ON => !self.motor_on,
            sense::RELAX | sense::READ_DATA_0 | sense::READ_DATA_1 => true,
            sense::ONEMEG_DRIVE => true,
            sense::SINGLE_SIDED => true,
            sense::DRIVE_PRESENT => false,
            sense::DISK_IN => self.media.is_none(),
            sense::WRITE_PROT => self.media.as_ref().is_none_or(|m| !m.is_read_only()),
            sense::TRACK_ZERO => self.track != 0,
            sense::TACHO => self.motor_on && ((now.as_nanos() / 1_666_667) & 1) != 0,
            sense::MFM_MODE => !self.mfm_mode,
            sense::READY => self.seek_deadline.is_some(),
            sense::TWOMEG_MEDIA => self.media.is_none(),
            _ => true,
        }
    }

    fn execute_strobe(&mut self, now: VirtTime) {
        if (self.control & control::DRIVE_ENABLE) == 0 {
            return;
        }
        let cmd = self.current_drive_addr();
        match cmd {
            drive_cmd::SEEK_POSITIVE => {
                self.step_dir = 1;
            }
            drive_cmd::SEEK_NEGATIVE => {
                self.step_dir = -1;
            }
            drive_cmd::STEP => {
                self.track = self.step_track(self.track, 1);
            }
            drive_cmd::MOTOR_ON => {
                self.motor_on = true;
                self.log_debug(now, "SWIM3 motor ON");
            }
            drive_cmd::MOTOR_OFF => {
                self.motor_on = false;
                self.log_debug(now, "SWIM3 motor OFF");
            }
            drive_cmd::EJECT => {
                if let Some(mut media) = self.media.take() {
                    let _ = media.flush();
                    self.guest_ejected = true;
                    self.cancel_transfer();
                    self.intr |= intr::DATA_CHANGED;
                    self.refresh_irq();
                    self.log_debug(now, "SWIM3 floppy ejected by guest");
                }
            }
            drive_cmd::SETMFM => {
                self.mfm_mode = true;
            }
            drive_cmd::SETGCR => {
                self.mfm_mode = false;
            }
            drive_cmd::RELAX => {}
            _ => {}
        }
    }

    fn step_track(&self, start: u8, steps: u8) -> u8 {
        if self.step_dir >= 0 {
            start.saturating_add(steps).min(FLOPPY_TRACKS - 1)
        } else {
            start.saturating_sub(steps)
        }
    }

    fn start_seek(&mut self, now: VirtTime) {
        if self.nseek == 0 {
            self.seek_deadline = None;
            self.intr |= intr::SEEK_DONE;
            return;
        }
        let target = self.step_track(self.track, self.nseek);
        let actual_steps = self.track.abs_diff(target).max(1);
        self.seek_target_track = target;
        self.seek_deadline = Some(now.saturating_add(u64::from(actual_steps) * STEP_TIME_NS));
        self.log_debug(
            now,
            format!(
                "SWIM3 seek start track {} -> {} (nseek={}, dir={})",
                self.track, target, self.nseek, self.step_dir
            ),
        );
    }

    fn start_action(&mut self, now: VirtTime) {
        self.cancel_transfer();
        self.scan_deadline = None;
        self.format_deadline = None;

        let Some(ref media) = self.media else {
            return;
        };

        if (self.control & control::FORMAT) != 0 {
            if media.is_read_only() {
                self.error |= error::WRITE_PROT;
                self.intr |= intr::ERROR_INTR;
                return;
            }
            self.transfer_mode = TransferMode::Format;
            self.formatted_current_action = false;
            self.format_deadline = Some(now.saturating_add(FORMAT_TIME_NS));
            self.log_debug(
                now,
                format!(
                    "SWIM3 format track={} head={} nsect={}",
                    self.track,
                    self.current_head(),
                    self.nsect
                ),
            );
            return;
        }

        if (self.control & control::WRITE_SECTORS) != 0 {
            if media.is_read_only() {
                self.error |= error::WRITE_PROT;
                self.intr |= intr::ERROR_INTR;
                return;
            }
            if self.nsect == 0 {
                self.intr |= intr::TRANSFER_DONE;
                return;
            }
            self.transfer_mode = TransferMode::Write;
            self.active_sector = self.initial_sector();
            self.log_debug(
                now,
                format!(
                    "SWIM3 write track={} head={} sec={} nsect={}",
                    self.track,
                    self.current_head(),
                    self.active_sector,
                    self.nsect
                ),
            );
            return;
        }

        // Read or sector header scan.
        self.scan_deadline = Some(now.saturating_add(SCAN_TIME_NS));
        if self.nsect > 0 {
            self.transfer_mode = TransferMode::Read;
            self.active_sector = self.initial_sector();
            self.log_debug(
                now,
                format!(
                    "SWIM3 read track={} head={} sec={} nsect={}",
                    self.track,
                    self.current_head(),
                    self.active_sector,
                    self.nsect
                ),
            );
        }
    }

    fn initial_sector(&self) -> u8 {
        if (1..=FLOPPY_SECTORS_PER_TRACK).contains(&self.sector) {
            self.sector
        } else {
            1
        }
    }

    fn sector_lba(track: u8, head: u8, sector: u8) -> u64 {
        (u64::from(track) * u64::from(FLOPPY_HEADS) + u64::from(head))
            * u64::from(FLOPPY_SECTORS_PER_TRACK)
            + u64::from(sector.saturating_sub(1))
    }

    fn format_current_track(&mut self, now: VirtTime) {
        self.format_current_track_with_stream(None, now);
    }

    fn format_current_track_with_stream(&mut self, stream: Option<&[u8]>, now: VirtTime) {
        let head = self.current_head();
        let Some(ref mut media) = self.media else {
            return;
        };
        if media.is_read_only() {
            self.error |= error::WRITE_PROT;
            self.intr |= intr::ERROR_INTR;
            self.refresh_irq();
            return;
        }
        let mut sectors =
            [[MFM_FORMAT_FILL; FLOPPY_SECTOR_SIZE]; FLOPPY_SECTORS_PER_TRACK as usize];
        if let Some(raw) = stream {
            Self::parse_mfm_format_stream(raw, &mut sectors);
        }
        for sec in 1..=FLOPPY_SECTORS_PER_TRACK {
            let offset = Self::sector_lba(self.track, head, sec) * FLOPPY_SECTOR_SIZE as u64;
            if let Err(err) = media.write_at(offset, &sectors[usize::from(sec - 1)]) {
                self.record_block_error(err);
                self.refresh_irq();
                return;
            }
        }
        let _ = media.flush();
        self.io_ops = self
            .io_ops
            .saturating_add(u64::from(FLOPPY_SECTORS_PER_TRACK));
        self.formatted_current_action = true;
        self.nsect = 0;
        self.ctrack = (head << 7) | (self.track & 0x7F);
        self.csect = FLOPPY_SECTORS_PER_TRACK;
        self.fmt_byte = MFM_SECTOR_SIZE_CODE;
        self.rot_sector = 1;
        self.intr |= intr::SEEN_SECTOR | intr::TRANSFER_DONE;
        self.format_deadline = None;
        self.refresh_irq();
        self.log_debug(
            now,
            format!("SWIM3 formatted track={} head={}", self.track, head),
        );
    }

    /// Extracts per-sector 512-byte payloads from a SWIM3 MFM format DMA stream if present.
    ///
    /// SWIM3 format streams encode IDAM (`0x99 0xFE <track> <head> <sector> <size>`) and
    /// data-field start (`0x99 0x0F <512 bytes>`) control tokens, terminated by `0x99 0x08`.
    fn parse_mfm_format_stream(
        raw: &[u8],
        sectors: &mut [[u8; FLOPPY_SECTOR_SIZE]; FLOPPY_SECTORS_PER_TRACK as usize],
    ) {
        let mut cur_sector: Option<u8> = None;
        let mut i = 0usize;
        while i + 1 < raw.len() {
            if raw[i] != 0x99 {
                i += 1;
                continue;
            }
            match raw[i + 1] {
                0x08 => break,
                0xFE if i + 6 <= raw.len() => {
                    let sec = raw[i + 4];
                    let size_code = raw[i + 5];
                    if (1..=FLOPPY_SECTORS_PER_TRACK).contains(&sec)
                        && size_code == MFM_SECTOR_SIZE_CODE
                    {
                        cur_sector = Some(sec);
                    } else {
                        cur_sector = None;
                    }
                    i += 6;
                }
                0x0F if i + 2 + FLOPPY_SECTOR_SIZE <= raw.len() => {
                    if let Some(sec) = cur_sector.take() {
                        sectors[usize::from(sec - 1)]
                            .copy_from_slice(&raw[i + 2..i + 2 + FLOPPY_SECTOR_SIZE]);
                    }
                    i += 2 + FLOPPY_SECTOR_SIZE;
                }
                _ => {
                    i += 2;
                }
            }
        }
    }

    fn record_block_error(&mut self, err: BlockError) {
        self.error |= match err {
            BlockError::ReadOnly => error::WRITE_PROT,
            BlockError::OutOfBounds => error::NO_SECTOR,
            BlockError::Io => error::DATA_CRC,
        };
        self.intr |= intr::ERROR_INTR;
    }

    fn fill_next_read_sector(&mut self) -> bool {
        if self.nsect == 0 {
            return false;
        }
        let head = self.current_head();
        let sec = self.active_sector;
        let offset = Self::sector_lba(self.track, head, sec) * FLOPPY_SECTOR_SIZE as u64;
        let Some(ref mut media) = self.media else {
            self.error |= error::NO_SECTOR;
            self.intr |= intr::ERROR_INTR;
            return false;
        };
        if let Err(err) = media.read_at(offset, &mut self.sector_buf) {
            self.record_block_error(err);
            return false;
        }
        self.sector_pos = 0;
        self.sector_len = FLOPPY_SECTOR_SIZE;
        self.ctrack = (head << 7) | (self.track & 0x7F);
        self.csect = sec;
        self.fmt_byte = MFM_SECTOR_SIZE_CODE;
        self.io_ops = self.io_ops.saturating_add(1);
        self.active_sector = if sec >= FLOPPY_SECTORS_PER_TRACK {
            1
        } else {
            sec + 1
        };
        self.nsect = self.nsect.saturating_sub(1);
        true
    }

    fn flush_write_sector(&mut self) -> bool {
        let head = self.current_head();
        let sec = self.active_sector;
        let offset = Self::sector_lba(self.track, head, sec) * FLOPPY_SECTOR_SIZE as u64;
        let Some(ref mut media) = self.media else {
            self.error |= error::NO_SECTOR;
            self.intr |= intr::ERROR_INTR;
            return false;
        };
        if let Err(err) = media.write_at(offset, &self.sector_buf) {
            self.record_block_error(err);
            return false;
        }
        self.sector_pos = 0;
        self.ctrack = (head << 7) | (self.track & 0x7F);
        self.csect = sec;
        self.fmt_byte = MFM_SECTOR_SIZE_CODE;
        self.io_ops = self.io_ops.saturating_add(1);
        self.active_sector = if sec >= FLOPPY_SECTORS_PER_TRACK {
            1
        } else {
            sec + 1
        };
        self.nsect = self.nsect.saturating_sub(1);
        true
    }

    /// Detects a SWIM3 MFM framed sector write stream (GAP2 + SYNC + `99 A1 99 A1 99 A1 99 FB 99 0F`
    /// + 512-byte payload + `99 04 ... 99 08`) and returns `(payload_start, consumed_len)`.
    fn find_mfm_write_payload(data: &[u8]) -> Option<(usize, usize)> {
        let search_limit = data.len().min(64);
        let mark_pos = data[..search_limit]
            .windows(SWIM3_MFM_DATA_MARK.len())
            .position(|w| w == SWIM3_MFM_DATA_MARK)?;
        let payload_start = mark_pos + SWIM3_MFM_DATA_MARK.len();
        let payload_end = payload_start + FLOPPY_SECTOR_SIZE;
        if payload_end > data.len() {
            return None;
        }
        // Advance consumed count past the trailing CRC/gap3/end-of-write (`0x99 0x08`) trailer.
        let trailer_end = data[payload_end..]
            .windows(2)
            .take(32)
            .position(|w| w == [0x99, 0x08])
            .map_or(payload_end, |pos| payload_end + pos + 2);
        Some((payload_start, trailer_end))
    }
}

impl DbdmaTarget for Swim3 {
    fn dma_read(&mut self, _key: u8, buf: &mut [u8], _is_last: bool) -> DbdmaStreamResult {
        if (self.control & control::DO_ACTION) == 0 || self.transfer_mode != TransferMode::Read {
            return DbdmaStreamResult::Stalled;
        }
        if self.sector_pos >= self.sector_len && self.nsect == 0 {
            return DbdmaStreamResult::Stalled;
        }

        // DMA is actively servicing this read; cancel any standalone scan fallback.
        self.scan_deadline = None;

        let mut written = 0usize;
        while written < buf.len() {
            if self.sector_pos >= self.sector_len && !self.fill_next_read_sector() {
                break;
            }
            let avail = self.sector_len - self.sector_pos;
            let chunk = avail.min(buf.len() - written);
            buf[written..written + chunk]
                .copy_from_slice(&self.sector_buf[self.sector_pos..self.sector_pos + chunk]);
            self.sector_pos += chunk;
            written += chunk;
        }

        let done = self.nsect == 0 && self.sector_pos >= self.sector_len;
        if done && self.error == 0 {
            self.intr |= intr::SEEN_SECTOR | intr::TRANSFER_DONE;
        }
        self.refresh_irq();

        if written == 0 {
            DbdmaStreamResult::Stalled
        } else {
            DbdmaStreamResult::Progress {
                transferred: written,
                end_of_record: done,
            }
        }
    }

    fn dma_write(&mut self, _key: u8, data: &[u8], _is_last: bool) -> DbdmaStreamResult {
        if (self.control & control::DO_ACTION) == 0 {
            return DbdmaStreamResult::Stalled;
        }

        match self.transfer_mode {
            TransferMode::Format => {
                if !self.formatted_current_action {
                    self.format_current_track_with_stream(Some(data), VirtTime::ZERO);
                }
                DbdmaStreamResult::Progress {
                    transferred: data.len(),
                    end_of_record: true,
                }
            }
            TransferMode::Write => {
                if self.nsect == 0 {
                    return DbdmaStreamResult::Stalled;
                }
                let mut consumed = 0usize;
                if self.sector_pos == 0
                    && let Some((payload_start, frame_end)) = Self::find_mfm_write_payload(data)
                {
                    self.sector_buf
                        .copy_from_slice(&data[payload_start..payload_start + FLOPPY_SECTOR_SIZE]);
                    self.sector_pos = FLOPPY_SECTOR_SIZE;
                    if self.flush_write_sector() {
                        consumed = frame_end;
                    }
                } else {
                    while consumed < data.len() && self.nsect > 0 {
                        let space = FLOPPY_SECTOR_SIZE - self.sector_pos;
                        let chunk = space.min(data.len() - consumed);
                        self.sector_buf[self.sector_pos..self.sector_pos + chunk]
                            .copy_from_slice(&data[consumed..consumed + chunk]);
                        self.sector_pos += chunk;
                        consumed += chunk;
                        if self.sector_pos == FLOPPY_SECTOR_SIZE && !self.flush_write_sector() {
                            break;
                        }
                    }
                }
                let done = self.nsect == 0;
                if done && self.error == 0 {
                    if let Some(ref mut media) = self.media {
                        let _ = media.flush();
                    }
                    self.intr |= intr::SEEN_SECTOR | intr::TRANSFER_DONE;
                }
                self.refresh_irq();
                if consumed == 0 {
                    DbdmaStreamResult::Stalled
                } else {
                    DbdmaStreamResult::Progress {
                        transferred: consumed,
                        end_of_record: done,
                    }
                }
            }
            _ => DbdmaStreamResult::Stalled,
        }
    }
}

impl Snapshotable for Swim3 {
    fn snapshot_id(&self) -> &'static str {
        "storage.swim3"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.data)?;
        writer.write_u8(self.error)?;
        writer.write_u8(self.mode_param)?;
        writer.write_u8(self.select)?;
        writer.write_u8(self.setup)?;
        writer.write_u8(self.control)?;
        writer.write_u8(self.intr)?;
        writer.write_u8(self.intr_enable)?;
        writer.write_u8(self.nseek)?;
        writer.write_u8(self.ctrack)?;
        writer.write_u8(self.csect)?;
        writer.write_u8(self.gap3)?;
        writer.write_u8(self.fmt_byte)?;
        writer.write_u8(self.sector)?;
        writer.write_u8(self.nsect)?;
        writer.write_u8(self.track)?;
        writer.write_u8(self.rot_sector)?;
        writer.write_u8(self.step_dir as u8)?;
        writer.write_u8(u8::from(self.motor_on))?;
        writer.write_u8(u8::from(self.mfm_mode))?;
        writer.write_u8(u8::from(self.guest_ejected))?;
        writer.write_u64(self.timer_deadline.map_or(u64::MAX, VirtTime::as_nanos))?;
        writer.write_u64(self.seek_deadline.map_or(u64::MAX, VirtTime::as_nanos))?;
        writer.write_u8(self.seek_target_track)?;
        writer.write_u64(self.scan_deadline.map_or(u64::MAX, VirtTime::as_nanos))?;
        writer.write_u64(self.format_deadline.map_or(u64::MAX, VirtTime::as_nanos))?;
        let mode_tag = match self.transfer_mode {
            TransferMode::Idle => 0u8,
            TransferMode::Read => 1u8,
            TransferMode::Write => 2u8,
            TransferMode::Format => 3u8,
        };
        writer.write_u8(mode_tag)?;
        writer.write_u8(self.active_sector)?;
        writer.write_bytes(&self.sector_buf)?;
        writer.write_u32(self.sector_pos as u32)?;
        writer.write_u32(self.sector_len as u32)?;
        writer.write_u8(u8::from(self.formatted_current_action))?;
        writer.write_u64(self.io_ops)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.data = reader.read_u8()?;
        self.error = reader.read_u8()?;
        self.mode_param = reader.read_u8()?;
        self.select = reader.read_u8()?;
        self.setup = reader.read_u8()?;
        self.control = reader.read_u8()?;
        self.intr = reader.read_u8()?;
        self.intr_enable = reader.read_u8()?;
        self.nseek = reader.read_u8()?;
        self.ctrack = reader.read_u8()?;
        self.csect = reader.read_u8()?;
        self.gap3 = reader.read_u8()?;
        self.fmt_byte = reader.read_u8()?;
        self.sector = reader.read_u8()?;
        self.nsect = reader.read_u8()?;
        self.track = reader.read_u8()?.min(FLOPPY_TRACKS - 1);
        self.rot_sector = reader.read_u8()?.clamp(1, FLOPPY_SECTORS_PER_TRACK);
        self.step_dir = if (reader.read_u8()? as i8) < 0 { -1 } else { 1 };
        self.motor_on = reader.read_u8()? != 0;
        self.mfm_mode = reader.read_u8()? != 0;
        self.guest_ejected = reader.read_u8()? != 0;
        let timer_ns = reader.read_u64()?;
        self.timer_deadline = (timer_ns != u64::MAX).then(|| VirtTime::from_nanos(timer_ns));
        let seek_ns = reader.read_u64()?;
        self.seek_deadline = (seek_ns != u64::MAX).then(|| VirtTime::from_nanos(seek_ns));
        self.seek_target_track = reader.read_u8()?.min(FLOPPY_TRACKS - 1);
        let scan_ns = reader.read_u64()?;
        self.scan_deadline = (scan_ns != u64::MAX).then(|| VirtTime::from_nanos(scan_ns));
        let format_ns = reader.read_u64()?;
        self.format_deadline = (format_ns != u64::MAX).then(|| VirtTime::from_nanos(format_ns));
        self.transfer_mode = match reader.read_u8()? {
            0 => TransferMode::Idle,
            1 => TransferMode::Read,
            2 => TransferMode::Write,
            3 => TransferMode::Format,
            _ => return Err(SnapshotError::CorruptData("invalid SWIM3 transfer mode")),
        };
        self.active_sector = reader.read_u8()?.clamp(1, FLOPPY_SECTORS_PER_TRACK);
        let buf = reader.read_bytes()?;
        if buf.len() != FLOPPY_SECTOR_SIZE {
            return Err(SnapshotError::CorruptData(
                "invalid SWIM3 sector buffer length",
            ));
        }
        self.sector_buf.copy_from_slice(&buf);
        self.sector_pos = (reader.read_u32()? as usize).min(FLOPPY_SECTOR_SIZE);
        self.sector_len = (reader.read_u32()? as usize).min(FLOPPY_SECTOR_SIZE);
        self.formatted_current_action = reader.read_u8()? != 0;
        self.io_ops = reader.read_u64()?;
        self.irq_asserted = false;
        self.refresh_irq();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicBool, Ordering};

    use rustyppc_core::snapshot::SnapshotResult;
    use rustyppc_debug::trace::NullTrace;

    use super::*;
    use crate::storage::MemoryBlock;

    struct TestIrq {
        level: AtomicBool,
    }

    impl TestIrq {
        fn new() -> Self {
            Self {
                level: AtomicBool::new(false),
            }
        }

        fn asserted(&self) -> bool {
            self.level.load(Ordering::Acquire)
        }
    }

    impl IrqSink for TestIrq {
        fn set_level(&self, _irq: IrqId, asserted: bool) {
            self.level.store(asserted, Ordering::Release);
        }

        fn pulse(&self, _irq: IrqId) {
            self.level.store(true, Ordering::Release);
        }
    }

    struct VecSnapshot {
        buf: Vec<u8>,
        pos: usize,
    }

    impl VecSnapshot {
        fn new() -> Self {
            Self {
                buf: Vec::new(),
                pos: 0,
            }
        }
    }

    impl SnapshotWriter for VecSnapshot {
        fn write_bool(&mut self, val: bool) -> SnapshotResult<()> {
            self.write_u8(u8::from(val))
        }
        fn write_u8(&mut self, val: u8) -> SnapshotResult<()> {
            self.buf.push(val);
            Ok(())
        }
        fn write_u16(&mut self, val: u16) -> SnapshotResult<()> {
            self.buf.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }
        fn write_u32(&mut self, val: u32) -> SnapshotResult<()> {
            self.buf.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }
        fn write_u64(&mut self, val: u64) -> SnapshotResult<()> {
            self.buf.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }
        fn write_i64(&mut self, val: i64) -> SnapshotResult<()> {
            self.buf.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }
        fn write_bytes(&mut self, bytes: &[u8]) -> SnapshotResult<()> {
            self.write_u32(bytes.len() as u32)?;
            self.buf.extend_from_slice(bytes);
            Ok(())
        }
    }

    impl SnapshotReader for VecSnapshot {
        fn read_bool(&mut self) -> SnapshotResult<bool> {
            Ok(self.read_u8()? != 0)
        }
        fn read_u8(&mut self) -> SnapshotResult<u8> {
            let mut b = [0u8; 1];
            self.read_exact(&mut b)?;
            Ok(b[0])
        }
        fn read_u16(&mut self) -> SnapshotResult<u16> {
            let mut b = [0u8; 2];
            self.read_exact(&mut b)?;
            Ok(u16::from_le_bytes(b))
        }
        fn read_u32(&mut self) -> SnapshotResult<u32> {
            let mut b = [0u8; 4];
            self.read_exact(&mut b)?;
            Ok(u32::from_le_bytes(b))
        }
        fn read_u64(&mut self) -> SnapshotResult<u64> {
            let mut b = [0u8; 8];
            self.read_exact(&mut b)?;
            Ok(u64::from_le_bytes(b))
        }
        fn read_i64(&mut self) -> SnapshotResult<i64> {
            let mut b = [0u8; 8];
            self.read_exact(&mut b)?;
            Ok(i64::from_le_bytes(b))
        }
        fn read_exact(&mut self, dst: &mut [u8]) -> SnapshotResult<()> {
            if self.pos + dst.len() > self.buf.len() {
                return Err(SnapshotError::UnexpectedEof);
            }
            dst.copy_from_slice(&self.buf[self.pos..self.pos + dst.len()]);
            self.pos += dst.len();
            Ok(())
        }
        fn read_bytes(&mut self) -> SnapshotResult<Vec<u8>> {
            let len = self.read_u32()? as usize;
            let mut out = vec![0u8; len];
            self.read_exact(&mut out)?;
            Ok(out)
        }
    }

    fn reg_off(r: u8) -> u64 {
        u64::from(r) << 4
    }

    fn sense_bit(swim: &mut Swim3, addr: u8, now: VirtTime) -> bool {
        if (addr & 0x08) != 0 {
            swim.write(reg_off(reg::CONTROL_BIS), control::SELECT, now);
        } else {
            swim.write(reg_off(reg::CONTROL_BIC), control::SELECT, now);
        }
        swim.write(reg_off(reg::SELECT), addr & 0x07, now);
        (swim.read(reg_off(reg::CONTROL_BIS), now) & status::DATA) != 0
    }

    fn strobe_cmd(swim: &mut Swim3, addr: u8, now: VirtTime) {
        if (addr & 0x08) != 0 {
            swim.write(reg_off(reg::CONTROL_BIS), control::SELECT, now);
        } else {
            swim.write(reg_off(reg::CONTROL_BIC), control::SELECT, now);
        }
        swim.write(reg_off(reg::SELECT), addr & 0x07, now);
        swim.write(reg_off(reg::SELECT), (addr & 0x07) | select::LSTRB, now);
        swim.write(reg_off(reg::SELECT), addr & 0x07, now);
    }

    #[test]
    fn superdrive_sense_mux_and_open_firmware_probe() {
        let irq = Arc::new(TestIrq::new());
        let media = Box::new(MemoryBlock::new(
            FLOPPY_HD_SIZE_BYTES as usize,
            FLOPPY_SECTOR_SIZE as u32,
            false,
        ));
        let mut swim = Swim3::new(Some(media), IrqId(19), irq, Arc::new(NullTrace));
        let t = VirtTime::ZERO;

        // Drive disabled -> drive presence reads high (no drive).
        assert!(sense_bit(&mut swim, sense::DRIVE_PRESENT, t));

        // Enable internal drive 1.
        swim.write(reg_off(reg::CONTROL_BIS), control::DRIVE_ENABLE, t);
        assert!(!sense_bit(&mut swim, sense::DRIVE_PRESENT, t));
        assert!(!sense_bit(&mut swim, sense::DISK_IN, t));
        assert!(sense_bit(&mut swim, sense::SINGLE_SIDED, t));
        assert!(sense_bit(&mut swim, sense::ONEMEG_DRIVE, t));
        assert!(!sense_bit(&mut swim, sense::TWOMEG_MEDIA, t));
        assert!(sense_bit(&mut swim, sense::WRITE_PROT, t));
        assert!(!sense_bit(&mut swim, sense::TRACK_ZERO, t));
        assert!(!sense_bit(&mut swim, sense::READY, t));

        // Verify Classic Mac OS `.Sony` 4-bit drive-ID probe via `status::RDDATA` (bit 2):
        // [sense(0x0F), sense(0x07), sense(0x06), sense(0x05)] -> 0b0011 (HD disk in) / 0b1011 (empty).
        let read_rddata_id = |sw: &mut Swim3| -> u8 {
            let mut id = 0u8;
            for addr in [
                sense::TWOMEG_MEDIA,
                sense::DRIVE_PRESENT,
                sense::SINGLE_SIDED,
                sense::ONEMEG_DRIVE,
            ] {
                if (addr & 0x08) != 0 {
                    sw.write(reg_off(reg::CONTROL_BIS), control::SELECT, t);
                } else {
                    sw.write(reg_off(reg::CONTROL_BIC), control::SELECT, t);
                }
                sw.write(reg_off(reg::SELECT), addr & 0x07, t);
                let bit = u8::from((sw.read(reg_off(reg::CONTROL_BIS), t) & status::RDDATA) != 0);
                id = (id << 1) | bit;
            }
            id
        };
        assert_eq!(read_rddata_id(&mut swim), 0b0011);

        // Read-only medium asserts active-low WRITE_PROT (DATA == 0).
        let ro = Box::new(MemoryBlock::new(
            FLOPPY_HD_SIZE_BYTES as usize,
            FLOPPY_SECTOR_SIZE as u32,
            true,
        ));
        swim.insert_media(ro, t);
        assert!(!sense_bit(&mut swim, sense::WRITE_PROT, t));

        // Ejecting clears DISK_IN (DATA == 1), switches drive-ID probe to 0b1011, and records guest_ejected.
        strobe_cmd(&mut swim, drive_cmd::EJECT, t);
        assert!(sense_bit(&mut swim, sense::DISK_IN, t));
        assert_eq!(read_rddata_id(&mut swim), 0b1011);
        assert!(swim.take_guest_ejected());
        assert!(!swim.take_guest_ejected());

        // Probing external drive 2 (`DRIVE_ENABLE = 0`) returns 0b1111 (no second drive).
        swim.write(reg_off(reg::CONTROL_BIC), control::DRIVE_ENABLE, t);
        swim.write(reg_off(reg::CONTROL_BIS), control::DRIVE2_ENABLE, t);
        assert_eq!(read_rddata_id(&mut swim), 0b1111);
    }

    #[test]
    fn timer_and_auto_seek_complete_on_virtual_time() {
        let irq = Arc::new(TestIrq::new());
        let media = Box::new(MemoryBlock::new(
            FLOPPY_HD_SIZE_BYTES as usize,
            FLOPPY_SECTOR_SIZE as u32,
            false,
        ));
        let mut swim = Swim3::new(
            Some(media),
            IrqId(19),
            Arc::clone(&irq) as Arc<dyn IrqSink>,
            Arc::new(NullTrace),
        );

        let t0 = VirtTime::from_nanos(1_000_000);
        swim.write(
            reg_off(reg::CONTROL_BIS),
            control::DRIVE_ENABLE | control::INTR_ENABLE,
            t0,
        );
        swim.write(
            reg_off(reg::INTR_ENABLE),
            intr::TIMER_DONE | intr::SEEK_DONE,
            t0,
        );

        // 1 MHz countdown timer: 10 us.
        swim.write(reg_off(reg::TIMER), 10, t0);
        assert_eq!(swim.read(reg_off(reg::TIMER), t0), 10);
        assert_eq!(
            swim.read(reg_off(reg::TIMER), VirtTime::from_nanos(1_004_000)),
            6
        );
        assert_eq!(
            swim.read(reg_off(reg::TIMER), VirtTime::from_nanos(1_010_000)),
            0
        );
        assert!(irq.asserted());
        assert_eq!(
            swim.read(reg_off(reg::INTR), VirtTime::from_nanos(1_010_000)) & intr::TIMER_DONE,
            intr::TIMER_DONE
        );
        assert!(!irq.asserted());

        // Hardware auto-seek +12 tracks inward.
        let t1 = VirtTime::from_nanos(2_000_000);
        strobe_cmd(&mut swim, drive_cmd::SEEK_POSITIVE, t1);
        swim.write(reg_off(reg::NSEEK), 12, t1);
        swim.write(reg_off(reg::CONTROL_BIS), control::DO_SEEK, t1);
        assert!(sense_bit(&mut swim, sense::READY, t1));

        let done_t = swim.next_deadline(t1).expect("seek deadline");
        swim.tick(done_t);
        assert_eq!(swim.read(reg_off(reg::NSEEK), done_t), 0);
        assert!(sense_bit(&mut swim, sense::TRACK_ZERO, done_t));
        assert!(irq.asserted());
        assert_eq!(
            swim.read(reg_off(reg::INTR), done_t) & intr::SEEK_DONE,
            intr::SEEK_DONE
        );

        // Sector scan reports current track 12 (head 1 remains selected from TRACK_ZERO sense).
        swim.write(reg_off(reg::CONTROL_BIC), control::DO_SEEK, done_t);
        swim.write(reg_off(reg::CONTROL_BIS), control::DO_ACTION, done_t);
        let scan_t = swim.next_deadline(done_t).expect("scan deadline");
        swim.tick(scan_t);
        assert_eq!(
            swim.read(reg_off(reg::INTR), scan_t) & intr::SEEN_SECTOR,
            intr::SEEN_SECTOR
        );
        assert_eq!(swim.read(reg_off(reg::CTRACK), scan_t), 0x80 | 12);
    }

    #[test]
    fn dma_sector_write_read_format_and_snapshot_roundtrip() {
        let irq = Arc::new(TestIrq::new());
        let media = Box::new(MemoryBlock::new(
            FLOPPY_HD_SIZE_BYTES as usize,
            FLOPPY_SECTOR_SIZE as u32,
            false,
        ));
        let mut swim = Swim3::new(Some(media), IrqId(19), irq, Arc::new(NullTrace));
        let t = VirtTime::from_nanos(10_000);

        swim.write(reg_off(reg::CONTROL_BIS), control::DRIVE_ENABLE, t);
        strobe_cmd(&mut swim, drive_cmd::MOTOR_ON, t);
        strobe_cmd(&mut swim, drive_cmd::SETMFM, t);
        // Step to track 3, select head 1, sector 5, 2 sectors.
        strobe_cmd(&mut swim, drive_cmd::SEEK_POSITIVE, t);
        for _ in 0..3 {
            strobe_cmd(&mut swim, drive_cmd::STEP, t);
        }
        swim.write(reg_off(reg::CONTROL_BIS), control::SELECT, t);
        swim.write(reg_off(reg::SECTOR), 5, t);
        swim.write(reg_off(reg::NSECT), 2, t);
        swim.write(
            reg_off(reg::CONTROL_BIS),
            control::WRITE_SECTORS | control::DO_ACTION,
            t,
        );

        let mut tx = vec![0u8; 1024];
        for (i, b) in tx.iter_mut().enumerate() {
            *b = (i.wrapping_mul(37) ^ 0xA5) as u8;
        }
        assert_eq!(
            swim.dma_write(0, &tx, true),
            DbdmaStreamResult::Progress {
                transferred: 1024,
                end_of_record: true,
            }
        );
        assert_eq!(swim.read(reg_off(reg::NSECT), t), 0);
        assert_eq!(
            swim.read(reg_off(reg::INTR), t) & intr::TRANSFER_DONE,
            intr::TRANSFER_DONE
        );
        swim.write(
            reg_off(reg::CONTROL_BIC),
            control::WRITE_SECTORS | control::DO_ACTION,
            t,
        );

        // Read back the same 2 sectors via DBDMA.
        swim.write(reg_off(reg::SECTOR), 5, t);
        swim.write(reg_off(reg::NSECT), 2, t);
        swim.write(reg_off(reg::CONTROL_BIS), control::DO_ACTION, t);
        let mut rx = vec![0u8; 1024];
        assert_eq!(
            swim.dma_read(0, &mut rx, true),
            DbdmaStreamResult::Progress {
                transferred: 1024,
                end_of_record: true,
            }
        );
        assert_eq!(rx, tx);
        assert_eq!(swim.read(reg_off(reg::CTRACK), t), 0x80 | 3);
        assert_eq!(swim.read(reg_off(reg::CSECT), t), 6);
        assert_eq!(swim.read(reg_off(reg::GAP3), t), MFM_SECTOR_SIZE_CODE);
        assert_eq!(swim.io_ops(), 4);

        // Format track 3 head 1 fills all 18 sectors with 0xF6.
        swim.write(reg_off(reg::CONTROL_BIC), control::DO_ACTION, t);
        swim.write(
            reg_off(reg::CONTROL_BIS),
            control::FORMAT | control::DO_ACTION,
            t,
        );
        assert_eq!(
            swim.dma_write(0, &[0u8; 64], true),
            DbdmaStreamResult::Progress {
                transferred: 64,
                end_of_record: true,
            }
        );
        swim.write(
            reg_off(reg::CONTROL_BIC),
            control::FORMAT | control::DO_ACTION,
            t,
        );
        swim.write(reg_off(reg::SECTOR), 5, t);
        swim.write(reg_off(reg::NSECT), 1, t);
        swim.write(reg_off(reg::CONTROL_BIS), control::DO_ACTION, t);
        let mut formatted = vec![0u8; 512];
        assert_eq!(
            swim.dma_read(0, &mut formatted, true),
            DbdmaStreamResult::Progress {
                transferred: 512,
                end_of_record: true,
            }
        );
        assert!(formatted.iter().all(|&b| b == MFM_FORMAT_FILL));

        // Snapshot roundtrip preserves track, mode, and io_ops.
        let mut snap = VecSnapshot::new();
        swim.save_state(&mut snap).expect("save_state");
        let mut restored = Swim3::new(
            None,
            IrqId(19),
            Arc::new(TestIrq::new()),
            Arc::new(NullTrace),
        );
        restored
            .load_state(swim.snapshot_version(), &mut snap)
            .expect("load_state");
        assert_eq!(restored.track, 3);
        assert_eq!(restored.io_ops(), swim.io_ops());
        assert!(restored.motor_on);
        assert!(restored.mfm_mode);
    }

    #[test]
    fn header_scan_reports_head_in_ctrack_mfm_fmt_and_rotates_sectors() {
        let irq = Arc::new(TestIrq::new());
        let media = Box::new(MemoryBlock::new(
            FLOPPY_HD_SIZE_BYTES as usize,
            FLOPPY_SECTOR_SIZE as u32,
            false,
        ));
        let mut swim = Swim3::new(Some(media), IrqId(19), irq, Arc::new(NullTrace));
        let mut t = VirtTime::from_nanos(10_000);

        swim.write(reg_off(reg::CONTROL_BIS), control::DRIVE_ENABLE, t);
        // Clearing gap3 (+0xC0 write) must not clobber MFM fmt (+0xC0 read == 0x02).
        swim.write(reg_off(reg::GAP3), 0x00, t);
        assert_eq!(swim.read(reg_off(reg::GAP3), t), MFM_SECTOR_SIZE_CODE);

        // Step to track 5, select head 1, and scan all 18 sectors + wrap back to 1.
        strobe_cmd(&mut swim, drive_cmd::SEEK_POSITIVE, t);
        for _ in 0..5 {
            strobe_cmd(&mut swim, drive_cmd::STEP, t);
        }
        swim.write(reg_off(reg::CONTROL_BIS), control::SELECT, t);
        for expected_sec in (1..=FLOPPY_SECTORS_PER_TRACK).chain(std::iter::once(1)) {
            swim.write(reg_off(reg::CONTROL_BIS), control::DO_ACTION, t);
            let dl = swim.next_deadline(t).expect("scan deadline");
            t = dl;
            swim.tick(t);
            assert_eq!(
                swim.read(reg_off(reg::INTR), t) & intr::SEEN_SECTOR,
                intr::SEEN_SECTOR
            );
            assert_eq!(swim.read(reg_off(reg::CTRACK), t), 0x80 | 5);
            assert_eq!(swim.read(reg_off(reg::CSECT), t), expected_sec);
            assert_eq!(swim.read(reg_off(reg::GAP3), t), MFM_SECTOR_SIZE_CODE);
            swim.write(reg_off(reg::CONTROL_BIC), control::DO_ACTION, t);
        }

        // MFM format DMA stream preserves sector payloads and stops at 0x99 0x08.
        let mut stream = Vec::new();
        stream.extend_from_slice(&[0x99, 0xA1, 0x99, 0xA1, 0x99, 0xA1, 0x99, 0xFE, 5, 1, 7, 2]);
        stream.extend_from_slice(&[0x99, 0x04, 0x99, 0x0F]);
        stream.extend_from_slice(&[0x5A; FLOPPY_SECTOR_SIZE]);
        stream.extend_from_slice(&[0x99, 0x04, 0x99, 0x08]);
        // Trailing record after end-of-track token (0x99 0x08) must be ignored.
        stream.extend_from_slice(&[0x99, 0xFE, 5, 1, 7, 2, 0x99, 0x0F]);
        stream.extend_from_slice(&[0xEE; FLOPPY_SECTOR_SIZE]);

        swim.write(
            reg_off(reg::CONTROL_BIS),
            control::FORMAT | control::DO_ACTION,
            t,
        );
        assert_eq!(
            swim.dma_write(0, &stream, true),
            DbdmaStreamResult::Progress {
                transferred: stream.len(),
                end_of_record: true,
            }
        );
        assert_eq!(swim.read(reg_off(reg::CTRACK), t), 0x80 | 5);
        assert_eq!(swim.read(reg_off(reg::GAP3), t), MFM_SECTOR_SIZE_CODE);
        swim.write(
            reg_off(reg::CONTROL_BIC),
            control::FORMAT | control::DO_ACTION,
            t,
        );

        // Sector 7 has stream payload 0x5A; sector 8 has default MFM fill 0xF6.
        swim.write(reg_off(reg::SECTOR), 7, t);
        swim.write(reg_off(reg::NSECT), 2, t);
        swim.write(reg_off(reg::CONTROL_BIS), control::DO_ACTION, t);
        let mut out = vec![0u8; FLOPPY_SECTOR_SIZE * 2];
        assert_eq!(
            swim.dma_read(0, &mut out, true),
            DbdmaStreamResult::Progress {
                transferred: FLOPPY_SECTOR_SIZE * 2,
                end_of_record: true,
            }
        );
        assert!(out[..FLOPPY_SECTOR_SIZE].iter().all(|&b| b == 0x5A));
        assert!(
            out[FLOPPY_SECTOR_SIZE..]
                .iter()
                .all(|&b| b == MFM_FORMAT_FILL)
        );
        swim.write(reg_off(reg::CONTROL_BIC), control::DO_ACTION, t);

        // Framed SWIM3 MFM write stream (GAP2 + SYNC + DAM + 99 0F + 512 B + CRC + 99 08) unwraps payload.
        let mut framed = Vec::new();
        framed.extend_from_slice(&[0x4E; 10]);
        framed.extend_from_slice(&[0x00; 12]);
        framed.extend_from_slice(&SWIM3_MFM_DATA_MARK);
        let mut expected_payload = [0u8; FLOPPY_SECTOR_SIZE];
        for (i, b) in expected_payload.iter_mut().enumerate() {
            *b = ((i * 13) ^ 0x5C) as u8;
        }
        framed.extend_from_slice(&expected_payload);
        framed.extend_from_slice(&[0x99, 0x04, 0x4E, 0x4E, 0x4E, 0x4E, 0x99, 0x08]);
        framed.resize(1024, 0x00);

        swim.write(reg_off(reg::GAP3), 0x00, t);
        swim.write(reg_off(reg::SECTOR), 8, t);
        swim.write(reg_off(reg::NSECT), 1, t);
        swim.write(
            reg_off(reg::CONTROL_BIS),
            control::WRITE_SECTORS | control::DO_ACTION,
            t,
        );
        assert_eq!(
            swim.dma_write(0, &framed, true),
            DbdmaStreamResult::Progress {
                transferred: 552,
                end_of_record: true,
            }
        );
        assert_eq!(swim.read(reg_off(reg::NSECT), t), 0);
        swim.write(
            reg_off(reg::CONTROL_BIC),
            control::WRITE_SECTORS | control::DO_ACTION,
            t,
        );

        // Read sector 8 back and confirm exact unwrapped 512-byte payload.
        swim.write(reg_off(reg::SECTOR), 8, t);
        swim.write(reg_off(reg::NSECT), 1, t);
        swim.write(reg_off(reg::CONTROL_BIS), control::DO_ACTION, t);
        let mut readback = [0u8; FLOPPY_SECTOR_SIZE];
        assert_eq!(
            swim.dma_read(0, &mut readback, true),
            DbdmaStreamResult::Progress {
                transferred: FLOPPY_SECTOR_SIZE,
                end_of_record: true,
            }
        );
        assert_eq!(readback, expected_payload);
    }
}
