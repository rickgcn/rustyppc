//! Apple `MESH` (Macintosh Enhanced SCSI Hardware) 8-bit SCSI controller.
//!
//! Models the 16-byte-strided Heathrow `MESH` register set (`BAR0 + 0x10000..=0x10FFF`,
//! `IRQ 12`, DBDMA channel 0) per *CHRP I/O Device Reference Chapter 12* and Apple Open Firmware
//! `mesh` `FCode` semantics, backed by the reusable [`ScsiBus`] target layer.
//!
//! # Unimplemented Hardware Scope
//!
//! - Target mode (`SEQ_TMODE`), disconnect/reselect (`EnReSel`), synchronous offset > 0
//!   hardware pacing (SDTR negotiates cleanly to asynchronous mode), and 32-bit wide SCSI
//!   signals (`Req32`/`Ack32`) are not modeled.

use std::collections::VecDeque;
use std::sync::Arc;

use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::dma::dbdma::{DbdmaStreamResult, DbdmaTarget};
use crate::storage::scsi::{SCSI_MAX_TARGETS, ScsiBus, ScsiDevice, ScsiPhase};

/// Heathrow `MESH_ID` value (`0xE2`).
pub const MESH_ID_HEATHROW: u8 = 0xE2;

/// Internal MESH hardware FIFO depth in bytes (`CHRPIO §12.5.3`).
const MESH_FIFO_DEPTH: usize = 16;

/// Sequence register bit masks (`CHRPIO Table 288`).
pub mod seq {
    pub const DMA_MODE: u8 = 0x80;
    pub const TMODE: u8 = 0x40;
    pub const ATN: u8 = 0x20;
    pub const ACT_NEG: u8 = 0x10;
    pub const CMD_MASK: u8 = 0x0F;

    pub const ARBITRATE: u8 = 0x01;
    pub const SELECT: u8 = 0x02;
    pub const COMMAND: u8 = 0x03;
    pub const STATUS: u8 = 0x04;
    pub const DATAOUT: u8 = 0x05;
    pub const DATAIN: u8 = 0x06;
    pub const MSGOUT: u8 = 0x07;
    pub const MSGIN: u8 = 0x08;
    pub const BUSFREE: u8 = 0x09;
    pub const ENPARITY: u8 = 0x0A;
    pub const DISPARITY: u8 = 0x0B;
    pub const ENRESEL: u8 = 0x0C;
    pub const DISRESEL: u8 = 0x0D;
    pub const RESETMESH: u8 = 0x0E;
    pub const FLUSHFIFO: u8 = 0x0F;
}

/// `BusStatus0` register bit masks (`CHRPIO Table 292`).
pub mod bs0 {
    pub const REQ32: u8 = 0x80;
    pub const ACK32: u8 = 0x40;
    pub const REQ: u8 = 0x20;
    pub const ACK: u8 = 0x10;
    pub const ATN: u8 = 0x08;
    pub const MSG: u8 = 0x04;
    pub const CD: u8 = 0x02;
    pub const IO: u8 = 0x01;
}

/// `BusStatus1` register bit masks (`CHRPIO Table 292`).
pub mod bs1 {
    pub const RST: u8 = 0x80;
    pub const BSY: u8 = 0x40;
    pub const SEL: u8 = 0x20;
}

/// Exception register bit masks (`CHRPIO Table 296`).
pub mod exc {
    pub const SEL_W_ATN: u8 = 0x20;
    pub const SELECTED: u8 = 0x10;
    pub const RESELECTED: u8 = 0x08;
    pub const ARB_LOST: u8 = 0x04;
    pub const PHASE_MM: u8 = 0x02;
    pub const SEL_TO: u8 = 0x01;
}

/// Error register bit masks (`CHRPIO Table 298`).
pub mod err {
    pub const UNEXP_DISC: u8 = 0x40;
    pub const SCSI_RESET: u8 = 0x20;
    pub const SEQ_ERR: u8 = 0x10;
    pub const PARITY_ERR0: u8 = 0x01;
}

/// `Interrupt` / `InterruptMask` register bit masks (`CHRPIO Tables 300/302`).
pub mod intr {
    pub const ERROR: u8 = 0x04;
    pub const EXCEPTION: u8 = 0x02;
    pub const CMD_DONE: u8 = 0x01;
    pub const ALL: u8 = 0x07;
}

/// Apple `MESH` 8-bit SCSI controller attached to a [`ScsiBus`] and DBDMA channel 0.
pub struct MeshScsi {
    bus: ScsiBus,
    xfer_count: u16,
    fifo: VecDeque<u8>,
    sequence: u8,
    status0_latch: u8,
    status1_latch: u8,
    exception: u8,
    error: u8,
    intr_mask: u8,
    interrupt: u8,
    source_id: u8,
    dest_id: u8,
    sync_parms: u8,
    sel_timeout: u8,
    arb_won: bool,
    parity_check: bool,
    resel_enabled: bool,
    active_phase: Option<ScsiPhase>,
    dma_mode: bool,
    active_atn: bool,
    ack_held: bool,
    remaining: usize,
    irq_line: IrqId,
    irq_sink: Arc<dyn IrqSink>,
    trace: Arc<dyn TraceSink>,
}

impl MeshScsi {
    /// Creates a Heathrow `MESH` controller attached to `targets` on `irq_line`.
    pub fn new(
        targets: [Option<ScsiDevice>; SCSI_MAX_TARGETS],
        irq_line: IrqId,
        irq_sink: Arc<dyn IrqSink>,
        trace: Arc<dyn TraceSink>,
    ) -> Self {
        Self {
            bus: ScsiBus::with_targets(targets),
            xfer_count: 0,
            fifo: VecDeque::with_capacity(MESH_FIFO_DEPTH),
            sequence: 0,
            status0_latch: 0,
            status1_latch: 0,
            exception: 0,
            error: 0,
            intr_mask: 0,
            interrupt: 0,
            source_id: 7,
            dest_id: 0,
            sync_parms: 0x02,
            sel_timeout: 0,
            arb_won: false,
            parity_check: false,
            resel_enabled: false,
            active_phase: None,
            dma_mode: false,
            active_atn: false,
            ack_held: false,
            remaining: 0,
            irq_line,
            irq_sink,
            trace,
        }
    }

    /// Creates a minimal empty-bus `MESH` controller with `NullTrace` (for tests).
    pub fn minimal(irq_line: IrqId, irq_sink: Arc<dyn IrqSink>) -> Self {
        Self::new(
            std::array::from_fn(|_| None),
            irq_line,
            irq_sink,
            Arc::new(NullTrace),
        )
    }

    pub fn bus(&self) -> &ScsiBus {
        &self.bus
    }

    pub fn bus_mut(&mut self) -> &mut ScsiBus {
        &mut self.bus
    }

    /// Returns `true` when an active `SEQ_DMA_MODE` information transfer phase is waiting for
    /// Heathrow DBDMA channel 0 to service it.
    pub fn is_dma_ready(&self) -> bool {
        self.dma_mode && self.active_phase.is_some()
    }

    /// Hardware reset of MESH registers and connected SCSI bus.
    pub fn reset(&mut self) {
        self.bus.reset_bus();
        self.reset_registers(false);
        self.sync_irq();
    }

    fn reset_registers(&mut self, set_cmd_done: bool) {
        self.xfer_count = 0;
        self.fifo.clear();
        self.sequence = 0;
        self.status0_latch = 0;
        self.status1_latch = 0;
        self.exception = 0;
        self.error = 0;
        self.intr_mask = 0;
        self.interrupt = if set_cmd_done { intr::CMD_DONE } else { 0 };
        self.source_id = 7;
        self.dest_id = 0;
        self.sync_parms = 0x02;
        self.sel_timeout = 0;
        self.arb_won = false;
        self.parity_check = false;
        self.resel_enabled = false;
        self.active_phase = None;
        self.dma_mode = false;
        self.active_atn = false;
        self.ack_held = false;
        self.remaining = 0;
    }

    fn sync_irq(&self) {
        let active = (self.interrupt & self.intr_mask & intr::ALL) != 0;
        self.irq_sink.set_level(self.irq_line, active);
    }

    fn refresh_interrupt_flags(&mut self) {
        if self.exception != 0 {
            self.interrupt |= intr::EXCEPTION;
        } else {
            self.interrupt &= !intr::EXCEPTION;
        }
        if self.error != 0 {
            self.interrupt |= intr::ERROR;
        } else {
            self.interrupt &= !intr::ERROR;
        }
        self.sync_irq();
    }

    fn live_bus_status0(&self) -> u8 {
        let mut s = self.status0_latch;
        if self.bus.is_busy() {
            s |= self.bus.phase().bus_bits();
            // CHRPIO Table 290: after an async info-transfer completes normally, MESH leaves ACK
            // asserted (and the target has negated REQ) until the next Sequence command negates ACK.
            if self.ack_held {
                s |= bs0::ACK;
            } else {
                s |= bs0::REQ;
            }
            if self.active_atn {
                s |= bs0::ATN;
            }
        }
        s
    }

    fn live_bus_status1(&self) -> u8 {
        let mut s = self.status1_latch;
        if self.bus.is_busy() || self.arb_won {
            s |= bs1::BSY;
        }
        s
    }

    /// Reads one byte from the 16-byte-strided MESH register space (`rel = offset - 0x10000`).
    pub fn read(&mut self, rel: u64) -> u64 {
        let val = match rel & 0xF0 {
            0x00 => (self.xfer_count & 0xFF) as u8,
            0x10 => (self.xfer_count >> 8) as u8,
            0x20 => self.read_fifo(),
            0x30 => self.sequence,
            0x40 => self.live_bus_status0(),
            0x50 => self.live_bus_status1(),
            0x60 => (self.fifo.len() as u8) & 0x1F,
            0x70 => self.exception,
            0x80 => self.error,
            0x90 => self.intr_mask,
            0xA0 => self.interrupt & intr::ALL,
            0xB0 => self.source_id,
            0xC0 => self.dest_id,
            0xD0 => self.sync_parms,
            0xE0 => MESH_ID_HEATHROW,
            0xF0 => self.sel_timeout,
            _ => 0,
        };
        u64::from(val)
    }

    /// Writes one byte to the 16-byte-strided MESH register space (`rel = offset - 0x10000`).
    pub fn write(&mut self, rel: u64, value: u64, now: VirtTime) {
        let byte = value as u8;
        match rel & 0xF0 {
            0x00 => {
                self.xfer_count = (self.xfer_count & 0xFF00) | u16::from(byte);
            }
            0x10 => {
                self.xfer_count = (self.xfer_count & 0x00FF) | (u16::from(byte) << 8);
            }
            0x20 => self.write_fifo(byte, now),
            0x30 => self.write_sequence(byte, now),
            0x40 => {
                if self.exception == 0 {
                    self.status0_latch = byte;
                }
            }
            0x50 => {
                let prev_rst = (self.status1_latch & bs1::RST) != 0;
                self.status1_latch = byte & (bs1::RST | bs1::BSY | bs1::SEL);
                if (byte & bs1::RST) != 0 && !prev_rst {
                    self.bus.reset_bus();
                    self.arb_won = false;
                    self.active_phase = None;
                    self.dma_mode = false;
                    self.active_atn = false;
                    self.ack_held = false;
                    self.remaining = 0;
                    self.fifo.clear();
                    self.error |= err::SCSI_RESET;
                    self.refresh_interrupt_flags();
                }
            }
            0x60 => {}
            0x70 => {
                self.exception &= !byte;
                self.refresh_interrupt_flags();
            }
            0x80 => {
                self.error &= !byte;
                self.refresh_interrupt_flags();
            }
            0x90 => {
                self.intr_mask = byte & intr::ALL;
                self.sync_irq();
            }
            0xA0 => {
                if (byte & intr::CMD_DONE) != 0 {
                    self.interrupt &= !intr::CMD_DONE;
                }
                if (byte & intr::EXCEPTION) != 0 {
                    self.exception = 0;
                    self.interrupt &= !intr::EXCEPTION;
                }
                if (byte & intr::ERROR) != 0 {
                    self.error = 0;
                    self.interrupt &= !intr::ERROR;
                }
                self.sync_irq();
            }
            0xB0 => self.source_id = byte & 0x07,
            0xC0 => self.dest_id = byte & 0x07,
            0xD0 => self.sync_parms = byte,
            0xE0 => {}
            0xF0 => self.sel_timeout = byte,
            _ => {}
        }
    }

    fn read_fifo(&mut self) -> u8 {
        let byte = self.fifo.pop_front().unwrap_or(0);
        // If a PIO incoming transfer is still active (>16 bytes), pump more bytes into FIFO.
        if !self.dma_mode
            && let Some(phase) = self.active_phase
            && matches!(
                phase,
                ScsiPhase::DataIn | ScsiPhase::Status | ScsiPhase::MsgIn
            )
        {
            self.pump_pio_in(phase);
        }
        byte
    }

    fn write_fifo(&mut self, byte: u8, now: VirtTime) {
        // CHRPIO §12.5.1: Writing to FIFO decrements TransferCount independent of whether a
        // command is already pending (allowing drivers to load TC, preload FIFO, then issue Cmd).
        if self.xfer_count > 0 {
            self.xfer_count -= 1;
        }
        if self.fifo.len() < MESH_FIFO_DEPTH {
            self.fifo.push_back(byte);
        }
        if !self.dma_mode
            && let Some(phase) = self.active_phase
            && matches!(
                phase,
                ScsiPhase::Command | ScsiPhase::DataOut | ScsiPhase::MsgOut
            )
        {
            if self.remaining > 0 {
                self.remaining -= 1;
            }
            self.pump_pio_out(phase, now);
        }
    }

    fn write_sequence(&mut self, byte: u8, now: VirtTime) {
        let cmd = byte & seq::CMD_MASK;
        self.sequence = byte;

        // Immediate non-interrupting control commands (CHRPIO Table 289).
        match cmd {
            seq::ENPARITY => {
                self.parity_check = true;
                return;
            }
            seq::DISPARITY => {
                self.parity_check = false;
                return;
            }
            seq::ENRESEL => {
                self.resel_enabled = true;
                return;
            }
            seq::DISRESEL => {
                self.resel_enabled = false;
                return;
            }
            seq::FLUSHFIFO => {
                self.fifo.clear();
                return;
            }
            seq::RESETMESH => {
                self.reset_registers(true);
                self.sync_irq();
                return;
            }
            _ => {}
        }

        // Issuing a new sequence command clears CmdDone and negates any held ACK (CHRPIO Table 290).
        self.interrupt &= !intr::CMD_DONE;
        self.active_phase = None;
        self.dma_mode = false;
        self.ack_held = false;
        self.active_atn = (byte & seq::ATN) != 0;

        if self
            .trace
            .is_enabled(TraceSubsystem::STORAGE, TraceLevel::Debug)
        {
            self.trace.record(
                now,
                None,
                TraceSubsystem::STORAGE,
                TraceLevel::Debug,
                TraceKind::Text(format!(
                    "mesh seq={byte:#04X} id={} tc={} fifo={} phase={:?}",
                    self.dest_id,
                    self.xfer_count,
                    self.fifo.len(),
                    self.bus.phase()
                )),
            );
        }

        match cmd {
            seq::ARBITRATE => {
                self.arb_won = true;
                self.interrupt |= intr::CMD_DONE;
                self.sync_irq();
            }
            seq::SELECT => {
                self.arb_won = false;
                let with_atn = (byte & seq::ATN) != 0;
                if self.bus.select(self.dest_id, with_atn) {
                    self.interrupt |= intr::CMD_DONE;
                } else {
                    self.exception |= exc::SEL_TO;
                    self.interrupt |= intr::CMD_DONE;
                }
                self.refresh_interrupt_flags();
            }
            seq::COMMAND => self.start_out_phase(ScsiPhase::Command, byte, now),
            seq::DATAOUT => self.start_out_phase(ScsiPhase::DataOut, byte, now),
            seq::MSGOUT => self.start_out_phase(ScsiPhase::MsgOut, byte, now),
            seq::STATUS => self.start_in_phase(ScsiPhase::Status, byte),
            seq::DATAIN => self.start_in_phase(ScsiPhase::DataIn, byte),
            seq::MSGIN => self.start_in_phase(ScsiPhase::MsgIn, byte),
            seq::BUSFREE => {
                self.arb_won = false;
                if self.bus.is_busy() {
                    // CHRPIO Table 290: if REQ is asserted by the target before BSY goes false,
                    // MESH reports PhaseMM and leaves the target connected in its current phase.
                    self.exception |= exc::PHASE_MM;
                }
                self.interrupt |= intr::CMD_DONE;
                self.refresh_interrupt_flags();
            }
            _ => {
                self.interrupt |= intr::CMD_DONE;
                self.sync_irq();
            }
        }
    }

    fn start_out_phase(&mut self, expected: ScsiPhase, seq_byte: u8, now: VirtTime) {
        if self.bus.phase() != expected {
            self.exception |= exc::PHASE_MM;
            self.interrupt |= intr::CMD_DONE;
            self.refresh_interrupt_flags();
            return;
        }
        let dma = (seq_byte & seq::DMA_MODE) != 0;
        // Preloaded FIFO + TC == 0 means drain only the preloaded FIFO bytes.
        // Empty FIFO + TC == 0 means 64 KiB transfer per CHRPIO §12.5.1.
        self.remaining = if self.xfer_count == 0 {
            if !self.fifo.is_empty() { 0 } else { 65536 }
        } else {
            usize::from(self.xfer_count)
        };
        self.active_phase = Some(expected);
        self.dma_mode = dma;
        if !dma {
            self.pump_pio_out(expected, now);
        }
    }

    fn pump_pio_out(&mut self, expected: ScsiPhase, _now: VirtTime) {
        if !self.fifo.is_empty() {
            let mut chunk = Vec::with_capacity(self.fifo.len());
            while let Some(b) = self.fifo.pop_front() {
                chunk.push(b);
            }
            let consumed = match expected {
                ScsiPhase::Command => self.bus.push_command(&chunk),
                ScsiPhase::DataOut => self.bus.push_data_out(&chunk),
                ScsiPhase::MsgOut => {
                    let keep_atn = self.active_atn || self.remaining > 0;
                    self.bus.push_msg_out(&chunk, keep_atn)
                }
                _ => 0,
            };
            // Put any unconsumed tail back in FIFO (phase changed early).
            for &b in &chunk[consumed..] {
                self.fifo.push_back(b);
            }
        }

        if self.remaining == 0 && self.fifo.is_empty() {
            self.active_phase = None;
            self.ack_held = self.bus.is_busy();
            self.interrupt |= intr::CMD_DONE;
            self.refresh_interrupt_flags();
        } else if self.bus.phase() != expected {
            // Target ended phase before TC/FIFO reached zero -> Phase Mismatch.
            self.active_phase = None;
            self.ack_held = false;
            self.exception |= exc::PHASE_MM;
            self.interrupt |= intr::CMD_DONE;
            self.refresh_interrupt_flags();
        }
    }

    fn start_in_phase(&mut self, expected: ScsiPhase, seq_byte: u8) {
        if self.bus.phase() != expected {
            self.exception |= exc::PHASE_MM;
            self.interrupt |= intr::CMD_DONE;
            self.refresh_interrupt_flags();
            return;
        }
        let dma = (seq_byte & seq::DMA_MODE) != 0;
        self.remaining = if self.xfer_count == 0 {
            65536
        } else {
            usize::from(self.xfer_count)
        };
        self.active_phase = Some(expected);
        self.dma_mode = dma;
        if !dma {
            self.pump_pio_in(expected);
        }
    }

    fn pump_pio_in(&mut self, expected: ScsiPhase) {
        let space = MESH_FIFO_DEPTH.saturating_sub(self.fifo.len());
        let want = self.remaining.min(space);
        if want > 0 {
            let mut tmp = [0u8; MESH_FIFO_DEPTH];
            let got = self.bus.pull_in(expected, &mut tmp[..want]);
            for &b in &tmp[..got] {
                self.fifo.push_back(b);
            }
            self.remaining = self.remaining.saturating_sub(got);
            self.xfer_count = (self.remaining & 0xFFFF) as u16;
        }

        if self.remaining == 0 {
            self.active_phase = None;
            self.ack_held = self.bus.is_busy();
            self.interrupt |= intr::CMD_DONE;
            self.refresh_interrupt_flags();
        } else if self.bus.phase() != expected {
            self.active_phase = None;
            self.ack_held = false;
            self.exception |= exc::PHASE_MM;
            self.interrupt |= intr::CMD_DONE;
            self.refresh_interrupt_flags();
        }
    }
}

impl DbdmaTarget for MeshScsi {
    fn dma_read(&mut self, _key: u8, buf: &mut [u8], _is_last: bool) -> DbdmaStreamResult {
        let Some(phase) = self.active_phase else {
            return DbdmaStreamResult::Stalled;
        };
        if !self.dma_mode
            || !matches!(
                phase,
                ScsiPhase::DataIn | ScsiPhase::Status | ScsiPhase::MsgIn
            )
        {
            return DbdmaStreamResult::Stalled;
        }
        let want = buf.len().min(self.remaining);
        if want == 0 {
            return DbdmaStreamResult::Stalled;
        }
        let got = self.bus.pull_in(phase, &mut buf[..want]);
        self.remaining = self.remaining.saturating_sub(got);
        self.xfer_count = (self.remaining & 0xFFFF) as u16;

        let end_of_record = if self.remaining == 0 {
            self.active_phase = None;
            self.dma_mode = false;
            self.ack_held = self.bus.is_busy();
            self.interrupt |= intr::CMD_DONE;
            self.refresh_interrupt_flags();
            true
        } else if self.bus.phase() != phase || got < want {
            self.active_phase = None;
            self.dma_mode = false;
            self.ack_held = false;
            self.exception |= exc::PHASE_MM;
            self.interrupt |= intr::CMD_DONE;
            self.refresh_interrupt_flags();
            true
        } else {
            false
        };

        DbdmaStreamResult::Progress {
            transferred: got,
            end_of_record,
        }
    }

    fn dma_write(&mut self, _key: u8, buf: &[u8], _is_last: bool) -> DbdmaStreamResult {
        let Some(phase) = self.active_phase else {
            return DbdmaStreamResult::Stalled;
        };
        if !self.dma_mode
            || !matches!(
                phase,
                ScsiPhase::Command | ScsiPhase::DataOut | ScsiPhase::MsgOut
            )
        {
            return DbdmaStreamResult::Stalled;
        }
        let want = buf.len().min(self.remaining);
        if want == 0 {
            return DbdmaStreamResult::Stalled;
        }
        let sent = match phase {
            ScsiPhase::Command => self.bus.push_command(&buf[..want]),
            ScsiPhase::DataOut => self.bus.push_data_out(&buf[..want]),
            ScsiPhase::MsgOut => {
                let keep_atn = self.active_atn || (self.remaining > want);
                self.bus.push_msg_out(&buf[..want], keep_atn)
            }
            _ => 0,
        };
        self.remaining = self.remaining.saturating_sub(sent);
        self.xfer_count = (self.remaining & 0xFFFF) as u16;

        let end_of_record = if self.remaining == 0 {
            self.active_phase = None;
            self.dma_mode = false;
            self.ack_held = self.bus.is_busy();
            self.interrupt |= intr::CMD_DONE;
            self.refresh_interrupt_flags();
            true
        } else if self.bus.phase() != phase || sent < want {
            self.active_phase = None;
            self.dma_mode = false;
            self.ack_held = false;
            self.exception |= exc::PHASE_MM;
            self.interrupt |= intr::CMD_DONE;
            self.refresh_interrupt_flags();
            true
        } else {
            false
        };

        DbdmaStreamResult::Progress {
            transferred: sent,
            end_of_record,
        }
    }
}

impl Snapshotable for MeshScsi {
    fn snapshot_id(&self) -> &'static str {
        "storage.mesh-scsi"
    }

    fn save_state(&self, w: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        w.write_u16(self.xfer_count)?;
        w.write_u8(self.fifo.len() as u8)?;
        for &b in &self.fifo {
            w.write_u8(b)?;
        }
        w.write_u8(self.sequence)?;
        w.write_u8(self.status0_latch)?;
        w.write_u8(self.status1_latch)?;
        w.write_u8(self.exception)?;
        w.write_u8(self.error)?;
        w.write_u8(self.intr_mask)?;
        w.write_u8(self.interrupt)?;
        w.write_u8(self.source_id)?;
        w.write_u8(self.dest_id)?;
        w.write_u8(self.sync_parms)?;
        w.write_u8(self.sel_timeout)?;
        w.write_u8(u8::from(self.arb_won))?;
        w.write_u8(u8::from(self.parity_check))?;
        w.write_u8(u8::from(self.resel_enabled))?;
        let phase_tag = match self.active_phase {
            None => 0u8,
            Some(ScsiPhase::BusFree) => 1,
            Some(ScsiPhase::DataOut) => 2,
            Some(ScsiPhase::DataIn) => 3,
            Some(ScsiPhase::Command) => 4,
            Some(ScsiPhase::Status) => 5,
            Some(ScsiPhase::MsgOut) => 6,
            Some(ScsiPhase::MsgIn) => 7,
        };
        w.write_u8(phase_tag)?;
        w.write_u8(u8::from(self.dma_mode))?;
        w.write_u8(u8::from(self.active_atn))?;
        w.write_u8(u8::from(self.ack_held))?;
        w.write_u32(self.remaining as u32)?;
        w.write_u32(self.bus.snapshot_version())?;
        self.bus.save_state(w)
    }

    fn load_state(&mut self, version: u32, r: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.xfer_count = r.read_u16()?;
        let fifo_len = usize::from(r.read_u8()?);
        if fifo_len > MESH_FIFO_DEPTH {
            return Err(SnapshotError::CorruptData("MESH FIFO exceeds 16 bytes"));
        }
        self.fifo.clear();
        for _ in 0..fifo_len {
            self.fifo.push_back(r.read_u8()?);
        }
        self.sequence = r.read_u8()?;
        self.status0_latch = r.read_u8()?;
        self.status1_latch = r.read_u8()?;
        self.exception = r.read_u8()?;
        self.error = r.read_u8()?;
        self.intr_mask = r.read_u8()?;
        self.interrupt = r.read_u8()?;
        self.source_id = r.read_u8()?;
        self.dest_id = r.read_u8()?;
        self.sync_parms = r.read_u8()?;
        self.sel_timeout = r.read_u8()?;
        self.arb_won = r.read_u8()? != 0;
        self.parity_check = r.read_u8()? != 0;
        self.resel_enabled = r.read_u8()? != 0;
        self.active_phase = match r.read_u8()? {
            0 => None,
            1 => Some(ScsiPhase::BusFree),
            2 => Some(ScsiPhase::DataOut),
            3 => Some(ScsiPhase::DataIn),
            4 => Some(ScsiPhase::Command),
            5 => Some(ScsiPhase::Status),
            6 => Some(ScsiPhase::MsgOut),
            7 => Some(ScsiPhase::MsgIn),
            _ => return Err(SnapshotError::CorruptData("invalid MESH active phase tag")),
        };
        self.dma_mode = r.read_u8()? != 0;
        self.active_atn = r.read_u8()? != 0;
        self.ack_held = r.read_u8()? != 0;
        self.remaining = r.read_u32()? as usize;
        let bus_ver = r.read_u32()?;
        self.bus.load_state(bus_ver, r)?;
        self.sync_irq();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::irq::heathrow::HeathrowIrq;
    use crate::storage::MemoryBlock;
    use crate::storage::scsi::ScsiDisk;

    #[test]
    fn mesh_pio_inquiry_and_dma_write_read_roundtrip() {
        let irq = Arc::new(HeathrowIrq::new());
        let mut mesh = MeshScsi::minimal(IrqId(12), irq.clone());
        mesh.bus_mut().attach(
            0,
            ScsiDevice::Disk(ScsiDisk::new(Box::new(MemoryBlock::new(
                8 * 512,
                512,
                false,
            )))),
        );
        let now = VirtTime::from_nanos(1000);

        // Enable all MESH interrupts.
        mesh.write(0x90, u64::from(intr::ALL), now);

        // Select empty ID 5 -> Selection Timeout exception.
        mesh.write(0xC0, 5, now);
        mesh.write(0x30, u64::from(seq::ARBITRATE), now);
        assert_eq!(mesh.read(0xA0) as u8 & intr::CMD_DONE, intr::CMD_DONE);
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x30, u64::from(seq::SELECT), now);
        assert_eq!(mesh.read(0x70) as u8 & exc::SEL_TO, exc::SEL_TO);
        mesh.write(0xA0, u64::from(intr::ALL), now);

        // Select ID 0 with ATN -> IDENTIFY -> INQUIRY (36 bytes via PIO).
        mesh.write(0xC0, 0, now);
        mesh.write(0x30, u64::from(seq::ARBITRATE), now);
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x30, u64::from(seq::SELECT | seq::ATN), now);
        assert_eq!(mesh.read(0x70), 0);
        assert_eq!(mesh.read(0x40) as u8 & 0x07, ScsiPhase::MsgOut.bus_bits());
        assert_eq!(mesh.read(0x50) as u8 & bs1::BSY, bs1::BSY);
        mesh.write(0xA0, u64::from(intr::ALL), now);

        // Preload TC=1, write IDENTIFY to FIFO (TC decrements to 0), issue MSGOUT without ATN.
        mesh.write(0x00, 1, now);
        mesh.write(0x20, 0x80, now);
        mesh.write(0x30, u64::from(seq::MSGOUT), now);
        assert_eq!(mesh.read(0xA0) as u8 & intr::CMD_DONE, intr::CMD_DONE);
        assert_eq!(mesh.read(0x40) as u8 & 0x07, ScsiPhase::Command.bus_bits());
        mesh.write(0xA0, u64::from(intr::ALL), now);

        // Send 6-byte INQUIRY CDB via TC=6 -> SEQ_COMMAND -> write FIFO.
        mesh.write(0x00, 6, now);
        mesh.write(0x30, u64::from(seq::COMMAND), now);
        for &b in &[0x12u8, 0, 0, 0, 36, 0] {
            mesh.write(0x20, u64::from(b), now);
        }
        assert_eq!(mesh.read(0xA0) as u8 & intr::CMD_DONE, intr::CMD_DONE);
        assert_eq!(mesh.read(0x40) as u8 & 0x07, ScsiPhase::DataIn.bus_bits());
        mesh.write(0xA0, u64::from(intr::ALL), now);

        // Read 36 bytes via PIO (spans multiple 16-byte FIFO refills).
        mesh.write(0x00, 36, now);
        mesh.write(0x30, u64::from(seq::DATAIN), now);
        let mut inq = Vec::with_capacity(36);
        for _ in 0..36 {
            inq.push(mesh.read(0x20) as u8);
        }
        assert_eq!(&inq[8..16], b"QUANTUM ");
        assert_eq!(mesh.read(0xA0) as u8 & intr::CMD_DONE, intr::CMD_DONE);
        mesh.write(0xA0, u64::from(intr::ALL), now);

        // Status + MsgIn + BusFree.
        mesh.write(0x00, 1, now);
        mesh.write(0x30, u64::from(seq::STATUS), now);
        assert_eq!(mesh.read(0x20), 0x00);
        // After normal async STATUS completion, MESH holds ACK asserted and target drops REQ.
        assert_eq!(mesh.read(0x40) as u8 & (bs0::REQ | bs0::ACK), bs0::ACK);
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x00, 1, now);
        mesh.write(0x30, u64::from(seq::MSGIN), now);
        assert_eq!(mesh.read(0x20), 0x00);
        assert_eq!(mesh.read(0x40) as u8 & bs0::REQ, 0);
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x30, u64::from(seq::BUSFREE), now);
        assert_eq!(mesh.read(0x50) as u8 & bs1::BSY, 0);

        // DMA WRITE(10) + DMA READ(10) of 512-byte sector 2.
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x30, u64::from(seq::SELECT), now);
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x00, 10, now);
        mesh.write(0x30, u64::from(seq::COMMAND), now);
        for &b in &[0x2Au8, 0, 0, 0, 0, 2, 0, 0, 1, 0] {
            mesh.write(0x20, u64::from(b), now);
        }
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x00, 0x00, now);
        mesh.write(0x10, 0x02, now); // 512 bytes
        mesh.write(0x30, u64::from(seq::DATAOUT | seq::DMA_MODE), now);
        assert!(mesh.is_dma_ready());
        let sector = [0x5Cu8; 512];
        assert_eq!(
            mesh.dma_write(0, &sector, true),
            DbdmaStreamResult::Progress {
                transferred: 512,
                end_of_record: true,
            }
        );
        assert!(!mesh.is_dma_ready());
        assert_eq!(mesh.read(0xA0) as u8 & intr::CMD_DONE, intr::CMD_DONE);
        mesh.write(0xA0, u64::from(intr::ALL), now);
        // Issuing BUSFREE while target still drives REQ in Status raises PhaseMM and keeps phase.
        mesh.write(0x30, u64::from(seq::BUSFREE), now);
        assert_eq!(mesh.read(0x70) as u8 & exc::PHASE_MM, exc::PHASE_MM);
        assert_eq!(mesh.read(0x40) as u8 & 0x07, ScsiPhase::Status.bus_bits());
        mesh.write(0xA0, u64::from(intr::ALL), now);
        // Complete Status + MsgIn -> target enters BusFree -> BUSFREE succeeds without PhaseMM.
        mesh.write(0x00, 1, now);
        mesh.write(0x30, u64::from(seq::STATUS), now);
        assert_eq!(mesh.read(0x20), 0x00);
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x00, 1, now);
        mesh.write(0x30, u64::from(seq::MSGIN), now);
        assert_eq!(mesh.read(0x20), 0x00);
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x30, u64::from(seq::BUSFREE), now);
        assert_eq!(mesh.read(0x70), 0);
        assert_eq!(mesh.read(0x50) as u8 & bs1::BSY, 0);

        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x30, u64::from(seq::SELECT), now);
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x00, 10, now);
        mesh.write(0x30, u64::from(seq::COMMAND), now);
        for &b in &[0x28u8, 0, 0, 0, 0, 2, 0, 0, 1, 0] {
            mesh.write(0x20, u64::from(b), now);
        }
        mesh.write(0xA0, u64::from(intr::ALL), now);
        mesh.write(0x00, 0x00, now);
        mesh.write(0x10, 0x02, now);
        mesh.write(0x30, u64::from(seq::DATAIN | seq::DMA_MODE), now);
        let mut out = [0u8; 512];
        assert_eq!(
            mesh.dma_read(0, &mut out, true),
            DbdmaStreamResult::Progress {
                transferred: 512,
                end_of_record: true,
            }
        );
        assert_eq!(out, sector);
    }
}
