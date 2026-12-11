//! Apple / CHRP Descriptor-Based DMA (`DBDMA`) controller (`CHRPIO Chapter 15`).
//!
//! Implements reusable little-endian DBDMA channels (each occupying a `0x100`-byte register
//! aperture) suitable for Apple Heathrow, Paddington, and `KeyLargo` Mac I/O ASICs. Channel
//! programs reside in guest physical memory accessed via [`DmaBus`]; attached peripheral
//! engines implement [`DbdmaTarget`] to supply or consume byte streams without cyclic ownership.
//!
//! # Unimplemented Hardware Scope
//!
//! - **64-bit host addressing (`CommandPtrHi`, `AddressHi`, `Data2PtrHi`)**: Registers are stored
//!   for readback, while physical addresses are truncated to 32-bit `PhysAddr` for 32-bit buses.
//! - **Memory-to-memory `Data2Ptr` transfers (`INPUT`/`OUTPUT` with `KEY_SYSTEM`/`KEY_DEVICE`)**:
//!   Standard Apple Mac I/O channels use `KEY_STREAM0..=3` for `INPUT`/`OUTPUT` and
//!   `KEY_SYSTEM`/`KEY_REGS`/`KEY_DEVICE` for `STORE_QUAD`/`LOAD_QUAD`.

use std::sync::Arc;

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::bus::{BusFault, BusResult, DmaBus};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

/// Size in bytes of one DBDMA channel register aperture (`0x100` bytes per channel).
pub const CHANNEL_STRIDE: u64 = 0x100;

/// Maximum descriptors retired in a single [`DbdmaChannel::step`] call to guard against
/// infinite self-branching guest descriptor rings.
const MAX_DESCRIPTORS_PER_STEP: usize = 1024;

/// DBDMA channel register offsets within a `0x100`-byte aperture (`CHRPIO Table 321`).
pub mod reg {
    pub const CHANNEL_CONTROL: u64 = 0x00;
    pub const CHANNEL_STATUS: u64 = 0x04;
    pub const COMMAND_PTR_HI: u64 = 0x08;
    pub const COMMAND_PTR_LO: u64 = 0x0C;
    pub const INTERRUPT_SELECT: u64 = 0x10;
    pub const BRANCH_SELECT: u64 = 0x14;
    pub const WAIT_SELECT: u64 = 0x18;
    pub const TRANSFER_MODES: u64 = 0x1C;
    pub const DATA2_PTR_HI: u64 = 0x20;
    pub const DATA2_PTR_LO: u64 = 0x24;
    pub const ADDRESS_HI: u64 = 0x2C;
}

/// Bitmasks for `ChannelControl` data half and `ChannelStatus` (`CHRPIO Table 326`).
pub mod status {
    pub const RUN: u16 = 1 << 15;
    pub const PAUSE: u16 = 1 << 14;
    pub const FLUSH: u16 = 1 << 13;
    pub const WAKE: u16 = 1 << 12;
    pub const DEAD: u16 = 1 << 11;
    pub const ACTIVE: u16 = 1 << 10;
    pub const BT: u16 = 1 << 8;
    pub const DEVICE_MASK: u16 = 0x00FF;
}

/// 4-bit `Command.cmd` opcodes (`CHRPIO Table 334`).
pub mod cmd {
    pub const OUTPUT_MORE: u8 = 0;
    pub const OUTPUT_LAST: u8 = 1;
    pub const INPUT_MORE: u8 = 2;
    pub const INPUT_LAST: u8 = 3;
    pub const STORE_QUAD: u8 = 4;
    pub const LOAD_QUAD: u8 = 5;
    pub const NOP: u8 = 6;
    pub const STOP: u8 = 7;
}

/// 3-bit `Command.key` address-space / stream selectors (`CHRPIO Table 335`).
pub mod key {
    pub const STREAM0: u8 = 0;
    pub const STREAM1: u8 = 1;
    pub const STREAM2: u8 = 2;
    pub const STREAM3: u8 = 3;
    pub const REGS: u8 = 5;
    pub const SYSTEM: u8 = 6;
    pub const DEVICE: u8 = 7;
}

/// 2-bit conditional action encodings for `Command.i`, `Command.b`, and `Command.w` (`CHRPIO Tables 338/340/342`).
pub mod cond {
    pub const NEVER: u8 = 0;
    pub const IF_TRUE: u8 = 1;
    pub const IF_FALSE: u8 = 2;
    pub const ALWAYS: u8 = 3;
}

/// Result of a single stream read or write against a [`DbdmaTarget`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DbdmaStreamResult {
    /// Device is not yet ready to transfer data; keep the current descriptor active.
    Stalled,
    /// Transferred `transferred` bytes (up to the requested slice length).
    ///
    /// When `end_of_record` is `true`, the current descriptor completes immediately even if
    /// `transferred < req_count`, recording the remaining bytes in `Command.resCount`.
    Progress {
        transferred: usize,
        end_of_record: bool,
    },
    /// Unrecoverable device error; transitions the channel to `ChannelStatus.dead`.
    Error,
}

/// Peripheral stream endpoint driven by a [`DbdmaChannel`].
pub trait DbdmaTarget {
    /// Transfers up to `buf.len()` bytes from the device into `buf` (`INPUT_MORE`/`INPUT_LAST`).
    fn dma_read(&mut self, key: u8, buf: &mut [u8], is_last: bool) -> DbdmaStreamResult;

    /// Transfers up to `buf.len()` bytes from `buf` to the device (`OUTPUT_MORE`/`OUTPUT_LAST`).
    fn dma_write(&mut self, key: u8, buf: &[u8], is_last: bool) -> DbdmaStreamResult;

    /// Returns `(mask, value)` to update `ChannelStatus.s7..s0` from hardware device state.
    fn device_status_bits(&self) -> Option<(u8, u8)> {
        None
    }

    /// Optional device-register read for `LOAD_QUAD` with `KEY_DEVICE`.
    fn reg_read(&mut self, _addr: u32, _size: AccessSize) -> Option<u32> {
        None
    }

    /// Optional device-register write for `STORE_QUAD` with `KEY_DEVICE`.
    fn reg_write(&mut self, _addr: u32, _size: AccessSize, _value: u32) -> bool {
        false
    }
}

/// Placeholder [`DbdmaTarget`] for unattached DBDMA channels; always stalls without faulting.
#[derive(Debug, Default, Clone, Copy)]
pub struct NullDbdmaTarget;

impl DbdmaTarget for NullDbdmaTarget {
    fn dma_read(&mut self, _key: u8, _buf: &mut [u8], _is_last: bool) -> DbdmaStreamResult {
        DbdmaStreamResult::Stalled
    }

    fn dma_write(&mut self, _key: u8, _buf: &[u8], _is_last: bool) -> DbdmaStreamResult {
        DbdmaStreamResult::Stalled
    }
}

/// Sink [`DbdmaTarget`] for unimplemented output-only channels (e.g. stubbed audio TX).
///
/// Consumes all `OUTPUT_MORE`/`OUTPUT_LAST` payload bytes so firmware DMA programs (such as the
/// boot chime) retire cleanly to `STOP`, while stalling `INPUT` transfers.
#[derive(Debug, Default, Clone, Copy)]
pub struct DrainDbdmaTarget;

impl DbdmaTarget for DrainDbdmaTarget {
    fn dma_read(&mut self, _key: u8, _buf: &mut [u8], _is_last: bool) -> DbdmaStreamResult {
        DbdmaStreamResult::Stalled
    }

    fn dma_write(&mut self, _key: u8, buf: &[u8], _is_last: bool) -> DbdmaStreamResult {
        DbdmaStreamResult::Progress {
            transferred: buf.len(),
            end_of_record: false,
        }
    }
}

/// Decoded 16-byte little-endian DBDMA command descriptor (`CHRPIO Table 333`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Descriptor {
    req_count: u16,
    cmd: u8,
    key: u8,
    i: u8,
    b: u8,
    w: u8,
    address: u32,
    cmd_dep: u32,
}

impl Descriptor {
    fn decode(raw: &[u8; 16]) -> Self {
        let req_count = u16::from_le_bytes([raw[0], raw[1]]);
        let command = u16::from_le_bytes([raw[2], raw[3]]);
        let address = u32::from_le_bytes([raw[4], raw[5], raw[6], raw[7]]);
        let cmd_dep = u32::from_le_bytes([raw[8], raw[9], raw[10], raw[11]]);
        Self {
            req_count,
            cmd: ((command >> 12) & 0xF) as u8,
            key: ((command >> 8) & 0x7) as u8,
            i: ((command >> 4) & 0x3) as u8,
            b: ((command >> 2) & 0x3) as u8,
            w: (command & 0x3) as u8,
            address,
            cmd_dep,
        }
    }
}

/// Single independent DBDMA channel engine (`0x100`-byte register block).
pub struct DbdmaChannel {
    channel_id: u8,
    status: u16,
    command_ptr_hi: u32,
    command_ptr_lo: u32,
    interrupt_select: u32,
    branch_select: u32,
    wait_select: u32,
    transfer_modes: u32,
    data2_ptr_hi: u32,
    data2_ptr_lo: u32,
    address_hi: u32,
    /// Bytes already transferred within the currently executing `INPUT`/`OUTPUT` descriptor.
    cur_offset: u16,
    /// Set when data transfer has completed but `Command.w` suspended descriptor retirement.
    waiting: bool,
    irq: Option<Arc<dyn IrqSink>>,
    irq_id: IrqId,
    trace: Arc<dyn TraceSink>,
}

impl DbdmaChannel {
    pub fn new(channel_id: u8, irq: Option<Arc<dyn IrqSink>>, irq_id: IrqId) -> Self {
        Self {
            channel_id,
            status: 0,
            command_ptr_hi: 0,
            command_ptr_lo: 0,
            interrupt_select: 0,
            branch_select: 0,
            wait_select: 0,
            transfer_modes: 0,
            data2_ptr_hi: 0,
            data2_ptr_lo: 0,
            address_hi: 0,
            cur_offset: 0,
            waiting: false,
            irq,
            irq_id,
            trace: Arc::new(NullTrace),
        }
    }

    pub fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        self.trace = trace;
    }

    pub fn channel_id(&self) -> u8 {
        self.channel_id
    }

    pub fn status(&self) -> u16 {
        self.status
    }

    pub fn command_ptr_lo(&self) -> u32 {
        self.command_ptr_lo
    }

    pub fn is_run(&self) -> bool {
        (self.status & status::RUN) != 0
    }

    pub fn is_active(&self) -> bool {
        (self.status & status::ACTIVE) != 0
    }

    /// Updates hardware-driven status bits `S7..S0` selected by `mask`.
    pub fn set_device_status(&mut self, mask: u8, value: u8) {
        let m = u16::from(mask);
        let v = u16::from(value);
        self.status = (self.status & !m) | (v & m);
    }

    pub fn reset(&mut self) {
        self.status = 0;
        self.command_ptr_hi = 0;
        self.command_ptr_lo = 0;
        self.interrupt_select = 0;
        self.branch_select = 0;
        self.wait_select = 0;
        self.transfer_modes = 0;
        self.data2_ptr_hi = 0;
        self.data2_ptr_lo = 0;
        self.address_hi = 0;
        self.cur_offset = 0;
        self.waiting = false;
    }

    /// Reads a little-endian channel register at offset `0x00..=0xFF`.
    pub fn read_reg(&self, offset: u64, size: AccessSize) -> BusResult<u64> {
        let reg_base = offset & !3;
        let word = self.read_reg_u32(reg_base);
        extract_le_lane(word, offset, size)
    }

    /// Writes a little-endian channel register at offset `0x00..=0xFF`.
    pub fn write_reg(&mut self, offset: u64, size: AccessSize, value: u64) -> BusResult<()> {
        let reg_base = offset & !3;
        let cur = if reg_base == reg::CHANNEL_CONTROL {
            0
        } else {
            self.read_reg_u32(reg_base)
        };
        let merged = merge_le_lane(cur, offset, size, value)?;
        self.write_reg_u32(reg_base, merged);
        Ok(())
    }

    fn read_reg_u32(&self, reg_base: u64) -> u32 {
        match reg_base {
            reg::CHANNEL_CONTROL => 0,
            reg::CHANNEL_STATUS => u32::from(self.status),
            reg::COMMAND_PTR_HI => self.command_ptr_hi,
            reg::COMMAND_PTR_LO => self.command_ptr_lo,
            reg::INTERRUPT_SELECT => self.interrupt_select,
            reg::BRANCH_SELECT => self.branch_select,
            reg::WAIT_SELECT => self.wait_select,
            reg::TRANSFER_MODES => self.transfer_modes,
            reg::DATA2_PTR_HI => self.data2_ptr_hi,
            reg::DATA2_PTR_LO => self.data2_ptr_lo,
            reg::ADDRESS_HI => self.address_hi,
            _ => 0,
        }
    }

    fn write_reg_u32(&mut self, reg_base: u64, val: u32) {
        match reg_base {
            reg::CHANNEL_CONTROL => self.apply_channel_control(val),
            reg::CHANNEL_STATUS => {} // Read-only per CHRPIO Table 322.
            reg::COMMAND_PTR_HI => {
                if (self.status & status::ACTIVE) == 0 {
                    self.command_ptr_hi = val;
                }
            }
            reg::COMMAND_PTR_LO => {
                // While `CHRPIO §15.4.4` states writes require `RUN=0` and `ACTIVE=0`, Apple
                // Heathrow DBDMA accepts `CommandPtrLo` updates whenever the channel is idle
                // (`ACTIVE=0`, including after `STOP`); Gossamer's `heathrow-ata` driver relies
                // on this to reload its descriptor ring between multi-batch (>512 KiB) transfers.
                if (self.status & status::ACTIVE) == 0 {
                    self.command_ptr_lo = val & !0x0F;
                    self.cur_offset = 0;
                    self.waiting = false;
                }
            }
            reg::INTERRUPT_SELECT => self.interrupt_select = val & 0x00FF_00FF,
            reg::BRANCH_SELECT => self.branch_select = val & 0x00FF_00FF,
            reg::WAIT_SELECT => self.wait_select = val & 0x00FF_00FF,
            reg::TRANSFER_MODES => self.transfer_modes = val,
            reg::DATA2_PTR_HI => self.data2_ptr_hi = val,
            reg::DATA2_PTR_LO => self.data2_ptr_lo = val,
            reg::ADDRESS_HI => self.address_hi = val,
            _ => {}
        }
    }

    fn apply_channel_control(&mut self, val: u32) {
        let mask = ((val >> 16) & 0xFFFF) as u16;
        let data = (val & 0xFFFF) as u16;

        // General-purpose S7..S0 state bits are freely writable by software.
        let dev_mask = mask & status::DEVICE_MASK;
        self.status = (self.status & !dev_mask) | (data & dev_mask);

        // PAUSE bit (bit 14).
        if (mask & status::PAUSE) != 0 {
            if (data & status::PAUSE) != 0 {
                self.status |= status::PAUSE;
                self.status &= !status::ACTIVE;
            } else {
                self.status &= !status::PAUSE;
                if (self.status & status::RUN) != 0 && (self.status & status::DEAD) == 0 {
                    self.status |= status::ACTIVE;
                }
            }
        }

        // RUN bit (bit 15).
        if (mask & status::RUN) != 0 {
            if (data & status::RUN) != 0 {
                let was_running = (self.status & status::RUN) != 0;
                self.status |= status::RUN;
                if !was_running {
                    self.cur_offset = 0;
                    self.waiting = false;
                    self.status &= !(status::BT | status::FLUSH);
                }
                if (self.status & (status::PAUSE | status::DEAD)) == 0 {
                    self.status |= status::ACTIVE;
                }
            } else {
                // Clearing RUN aborts channel execution and clears DEAD per CHRPIO Table 326.
                self.status &=
                    !(status::RUN | status::ACTIVE | status::DEAD | status::FLUSH | status::WAKE);
                self.cur_offset = 0;
                self.waiting = false;
            }
        }

        // FLUSH bit (bit 13): only latches while the channel is running and not DEAD.
        // Clearing RUN alongside FLUSH=1 (e.g. `IODBDMAStop`) leaves the channel halted with
        // FLUSH=0 so callers spinning on `(status & (FLUSH | ACTIVE)) == 0` complete immediately.
        if (mask & status::FLUSH) != 0 {
            if (data & status::FLUSH) != 0
                && (self.status & status::RUN) != 0
                && (self.status & status::DEAD) == 0
            {
                self.status |= status::FLUSH;
            } else {
                self.status &= !status::FLUSH;
            }
        }

        // WAKE bit (bit 12): reactivates a STOP-idled channel while RUN=1, PAUSE=0, DEAD=0.
        if (mask & status::WAKE) != 0
            && (data & status::WAKE) != 0
            && (self.status & status::RUN) != 0
            && (self.status & (status::PAUSE | status::DEAD)) == 0
        {
            self.status |= status::WAKE | status::ACTIVE;
        }
    }

    /// Completes any pending software `FLUSH` request without advancing descriptors.
    ///
    /// Per `CHRPIO §15.4.3` and `§15.6`, asserting `FLUSH` on a running stream descriptor
    /// (`INPUT_MORE`/`INPUT_LAST`/`OUTPUT_MORE`/`OUTPUT_LAST`) updates `resCount` and
    /// `xferStatus | ACTIVE | FLUSH` in memory—even when zero bytes have transferred yet—before
    /// clearing `ChannelStatus.FLUSH`. Returns `true` if a descriptor status writeback occurred.
    pub fn flush(&mut self, dma: &dyn DmaBus) -> bool {
        if (self.status & status::FLUSH) == 0 {
            return false;
        }
        let mut wrote_back = false;
        if (self.status & status::RUN) != 0
            && (self.status & status::DEAD) == 0
            && ((self.status & status::ACTIVE) != 0 || self.cur_offset > 0)
            && let Ok(desc) = self.fetch_descriptor(dma)
            && matches!(
                desc.cmd,
                cmd::INPUT_MORE | cmd::INPUT_LAST | cmd::OUTPUT_MORE | cmd::OUTPUT_LAST
            )
        {
            let res_count = desc.req_count.saturating_sub(self.cur_offset);
            let xfer = self.status | status::ACTIVE | status::FLUSH;
            let _ = self.write_status(dma, res_count, xfer);
            wrote_back = true;
        }
        self.status &= !status::FLUSH;
        wrote_back
    }

    /// Executes ready descriptors on this channel against `dma` and `target` until a `STOP`,
    /// `PAUSE`, `DEAD`, `WAIT`, or device stall is reached.
    ///
    /// Returns `true` if at least one descriptor progressed or flushed.
    pub fn step(&mut self, dma: &dyn DmaBus, target: &mut dyn DbdmaTarget, now: VirtTime) -> bool {
        let mut any_progress = false;

        for _ in 0..MAX_DESCRIPTORS_PER_STEP {
            // Handle pending FLUSH even if a channel is paused or stalled mid-descriptor.
            if self.flush(dma) {
                any_progress = true;
            }

            if (self.status & status::RUN) == 0
                || (self.status & status::ACTIVE) == 0
                || (self.status & (status::PAUSE | status::DEAD)) != 0
            {
                break;
            }

            let desc = match self.fetch_descriptor(dma) {
                Ok(d) => d,
                Err(_) => {
                    self.enter_dead(dma, 0, now, "descriptor fetch bus fault");
                    return true;
                }
            };
            // CHRPIO Table 326: WAKE clears immediately after command fetch.
            self.status &= !status::WAKE;

            match desc.cmd {
                cmd::STOP => {
                    // CHRPIO §15.7.6: STOP clears ACTIVE without modifying CommandPtr or memory.
                    self.status &= !status::ACTIVE;
                    self.cur_offset = 0;
                    self.waiting = false;
                    if self
                        .trace
                        .is_enabled(TraceSubsystem::DBDMA, TraceLevel::Trace)
                    {
                        self.trace.record(
                            now,
                            None,
                            TraceSubsystem::DBDMA,
                            TraceLevel::Trace,
                            TraceKind::Text(format!(
                                "ch{} STOP at {:#010X}",
                                self.channel_id, self.command_ptr_lo
                            )),
                        );
                    }
                    break;
                }
                cmd::NOP => {
                    if !self.check_wait(&desc, target) {
                        break;
                    }
                    if !self.retire_descriptor(dma, &desc, 0, true, now) {
                        return true;
                    }
                    any_progress = true;
                }
                cmd::STORE_QUAD => {
                    if !self.waiting && !self.exec_store_quad(dma, target, &desc, now) {
                        return true;
                    }
                    if !self.check_wait(&desc, target) {
                        self.waiting = true;
                        break;
                    }
                    self.waiting = false;
                    if !self.retire_descriptor(dma, &desc, 0, false, now) {
                        return true;
                    }
                    any_progress = true;
                }
                cmd::LOAD_QUAD => {
                    if !self.waiting && !self.exec_load_quad(dma, target, &desc, now) {
                        return true;
                    }
                    if !self.check_wait(&desc, target) {
                        self.waiting = true;
                        break;
                    }
                    self.waiting = false;
                    if !self.retire_descriptor(dma, &desc, 0, false, now) {
                        return true;
                    }
                    any_progress = true;
                }
                cmd::INPUT_MORE | cmd::INPUT_LAST => {
                    let is_last = desc.cmd == cmd::INPUT_LAST;
                    let completed_res = if self.waiting {
                        Some(desc.req_count.saturating_sub(self.cur_offset))
                    } else {
                        match self.exec_input(dma, target, &desc, is_last, now) {
                            StreamStep::Done(res_count) => Some(res_count),
                            StreamStep::Stalled(progressed) => {
                                any_progress |= progressed;
                                break;
                            }
                            StreamStep::Fault => return true,
                        }
                    };
                    if let Some(res_count) = completed_res {
                        if !self.check_wait(&desc, target) {
                            self.waiting = true;
                            break;
                        }
                        self.waiting = false;
                        self.cur_offset = 0;
                        if !self.retire_descriptor(dma, &desc, res_count, true, now) {
                            return true;
                        }
                        any_progress = true;
                    }
                }
                cmd::OUTPUT_MORE | cmd::OUTPUT_LAST => {
                    let is_last = desc.cmd == cmd::OUTPUT_LAST;
                    let completed_res = if self.waiting {
                        Some(desc.req_count.saturating_sub(self.cur_offset))
                    } else {
                        match self.exec_output(dma, target, &desc, is_last, now) {
                            StreamStep::Done(res_count) => Some(res_count),
                            StreamStep::Stalled(progressed) => {
                                any_progress |= progressed;
                                break;
                            }
                            StreamStep::Fault => return true,
                        }
                    };
                    if let Some(res_count) = completed_res {
                        if !self.check_wait(&desc, target) {
                            self.waiting = true;
                            break;
                        }
                        self.waiting = false;
                        self.cur_offset = 0;
                        if !self.retire_descriptor(dma, &desc, res_count, true, now) {
                            return true;
                        }
                        any_progress = true;
                    }
                }
                _ => {
                    self.enter_dead(dma, 0, now, "reserved DBDMA command opcode");
                    return true;
                }
            }
        }

        any_progress
    }

    fn fetch_descriptor(&self, dma: &dyn DmaBus) -> BusResult<Descriptor> {
        let mut raw = [0u8; 16];
        dma.read_bytes(PhysAddr::from_u32(self.command_ptr_lo), &mut raw)?;
        Ok(Descriptor::decode(&raw))
    }

    fn write_status(&self, dma: &dyn DmaBus, res_count: u16, xfer_status: u16) -> BusResult<()> {
        let word = (u32::from(xfer_status) << 16) | u32::from(res_count);
        let pa = PhysAddr::from_u32(self.command_ptr_lo.wrapping_add(12));
        dma.write_bytes(pa, &word.to_le_bytes())
    }

    fn sync_target_status(&mut self, target: &dyn DbdmaTarget) {
        if let Some((mask, value)) = target.device_status_bits() {
            self.set_device_status(mask, value);
        }
    }

    /// Returns `true` if command completion may proceed (`WAIT` condition not asserted).
    fn check_wait(&mut self, desc: &Descriptor, target: &dyn DbdmaTarget) -> bool {
        self.sync_target_status(target);
        if desc.w == cond::NEVER {
            return true;
        }
        let cond_bit = eval_select(self.status as u8, self.wait_select);
        !eval_cond(desc.w, cond_bit)
    }

    fn retire_descriptor(
        &mut self,
        dma: &dyn DmaBus,
        desc: &Descriptor,
        res_count: u16,
        allow_branch: bool,
        now: VirtTime,
    ) -> bool {
        let branch_taken = if allow_branch && desc.b != cond::NEVER {
            let cond_bit = eval_select(self.status as u8, self.branch_select);
            eval_cond(desc.b, cond_bit)
        } else {
            false
        };

        if branch_taken {
            self.status |= status::BT;
        } else {
            self.status &= !status::BT;
        }

        let xfer_status = (self.status | status::ACTIVE) & !status::FLUSH;
        if self.write_status(dma, res_count, xfer_status).is_err() {
            self.enter_dead(dma, res_count, now, "status writeback bus fault");
            return false;
        }

        let next_ptr = if branch_taken {
            desc.cmd_dep & !0x0F
        } else {
            self.command_ptr_lo.wrapping_add(16)
        };
        self.command_ptr_lo = next_ptr;

        if desc.i != cond::NEVER {
            let cond_bit = eval_select(self.status as u8, self.interrupt_select);
            if eval_cond(desc.i, cond_bit) {
                self.raise_irq(now);
            }
        }
        true
    }

    fn exec_input(
        &mut self,
        dma: &dyn DmaBus,
        target: &mut dyn DbdmaTarget,
        desc: &Descriptor,
        is_last: bool,
        now: VirtTime,
    ) -> StreamStep {
        let remaining = usize::from(desc.req_count.saturating_sub(self.cur_offset));
        if remaining == 0 {
            return StreamStep::Done(0);
        }

        let mut buf = vec![0u8; remaining];
        match target.dma_read(desc.key, &mut buf, is_last) {
            DbdmaStreamResult::Stalled => StreamStep::Stalled(false),
            DbdmaStreamResult::Error => {
                self.enter_dead(dma, remaining as u16, now, "input target error");
                StreamStep::Fault
            }
            DbdmaStreamResult::Progress {
                transferred,
                end_of_record,
            } => {
                let count = transferred.min(remaining);
                if count > 0 {
                    let dst_pa = desc.address.wrapping_add(u32::from(self.cur_offset));
                    if dma
                        .write_bytes(PhysAddr::from_u32(dst_pa), &buf[..count])
                        .is_err()
                    {
                        self.enter_dead(dma, remaining as u16, now, "input RAM write fault");
                        return StreamStep::Fault;
                    }
                    if self
                        .trace
                        .is_enabled(TraceSubsystem::DBDMA, TraceLevel::Debug)
                    {
                        self.trace.record(
                            now,
                            None,
                            TraceSubsystem::DBDMA,
                            TraceLevel::Debug,
                            TraceKind::Dma {
                                channel: self.channel_id,
                                write: true,
                                addr: PhysAddr::from_u32(dst_pa),
                                len: count as u32,
                            },
                        );
                    }
                    self.cur_offset = self.cur_offset.saturating_add(count as u16);
                }

                let left = desc.req_count.saturating_sub(self.cur_offset);
                if left == 0 || end_of_record {
                    StreamStep::Done(left)
                } else {
                    StreamStep::Stalled(count > 0)
                }
            }
        }
    }

    fn exec_output(
        &mut self,
        dma: &dyn DmaBus,
        target: &mut dyn DbdmaTarget,
        desc: &Descriptor,
        is_last: bool,
        now: VirtTime,
    ) -> StreamStep {
        let remaining = usize::from(desc.req_count.saturating_sub(self.cur_offset));
        if remaining == 0 {
            return StreamStep::Done(0);
        }

        let src_pa = desc.address.wrapping_add(u32::from(self.cur_offset));
        let mut buf = vec![0u8; remaining];
        if dma
            .read_bytes(PhysAddr::from_u32(src_pa), &mut buf)
            .is_err()
        {
            self.enter_dead(dma, remaining as u16, now, "output RAM read fault");
            return StreamStep::Fault;
        }

        match target.dma_write(desc.key, &buf, is_last) {
            DbdmaStreamResult::Stalled => StreamStep::Stalled(false),
            DbdmaStreamResult::Error => {
                self.enter_dead(dma, remaining as u16, now, "output target error");
                StreamStep::Fault
            }
            DbdmaStreamResult::Progress {
                transferred,
                end_of_record,
            } => {
                let count = transferred.min(remaining);
                if count > 0 {
                    if self
                        .trace
                        .is_enabled(TraceSubsystem::DBDMA, TraceLevel::Debug)
                    {
                        self.trace.record(
                            now,
                            None,
                            TraceSubsystem::DBDMA,
                            TraceLevel::Debug,
                            TraceKind::Dma {
                                channel: self.channel_id,
                                write: false,
                                addr: PhysAddr::from_u32(src_pa),
                                len: count as u32,
                            },
                        );
                    }
                    self.cur_offset = self.cur_offset.saturating_add(count as u16);
                }
                let left = desc.req_count.saturating_sub(self.cur_offset);
                if left == 0 || end_of_record {
                    StreamStep::Done(left)
                } else {
                    StreamStep::Stalled(count > 0)
                }
            }
        }
    }

    fn exec_store_quad(
        &mut self,
        dma: &dyn DmaBus,
        target: &mut dyn DbdmaTarget,
        desc: &Descriptor,
        now: VirtTime,
    ) -> bool {
        let (size, aligned_addr) = quad_size_and_addr(desc.req_count, desc.address);
        let bytes = desc.cmd_dep.to_le_bytes();
        match desc.key {
            key::SYSTEM => {
                if dma
                    .write_bytes(PhysAddr::from_u32(aligned_addr), &bytes[..size.byte_len()])
                    .is_err()
                    && !target.reg_write(aligned_addr, size, desc.cmd_dep)
                {
                    self.enter_dead(dma, 0, now, "STORE_QUAD system write fault");
                    return false;
                }
            }
            key::REGS => {
                let reg_off = u64::from(aligned_addr & 0xFF);
                let _ = self.write_reg(reg_off, size, u64::from(desc.cmd_dep));
            }
            key::DEVICE => {
                let _ = target.reg_write(aligned_addr, size, desc.cmd_dep);
            }
            _ => {
                self.enter_dead(dma, 0, now, "STORE_QUAD invalid key");
                return false;
            }
        }
        true
    }

    fn exec_load_quad(
        &mut self,
        dma: &dyn DmaBus,
        target: &mut dyn DbdmaTarget,
        desc: &Descriptor,
        now: VirtTime,
    ) -> bool {
        let (size, aligned_addr) = quad_size_and_addr(desc.req_count, desc.address);
        let loaded = match desc.key {
            key::SYSTEM => {
                let mut bytes = [0u8; 4];
                if dma
                    .read_bytes(
                        PhysAddr::from_u32(aligned_addr),
                        &mut bytes[..size.byte_len()],
                    )
                    .is_ok()
                {
                    u32::from_le_bytes(bytes)
                } else if let Some(val) = target.reg_read(aligned_addr, size) {
                    val
                } else {
                    self.enter_dead(dma, 0, now, "LOAD_QUAD system read fault");
                    return false;
                }
            }
            key::REGS => {
                let reg_off = u64::from(aligned_addr & 0xFF);
                self.read_reg(reg_off, size).unwrap_or(0) as u32
            }
            key::DEVICE => target.reg_read(aligned_addr, size).unwrap_or(0),
            _ => {
                self.enter_dead(dma, 0, now, "LOAD_QUAD invalid key");
                return false;
            }
        };

        // Write loaded value back into the descriptor's `cmdDep` (`data32`) slot at +0x08.
        let dst_pa = PhysAddr::from_u32(self.command_ptr_lo.wrapping_add(8));
        if dma.write_bytes(dst_pa, &loaded.to_le_bytes()).is_err() {
            self.enter_dead(dma, 0, now, "LOAD_QUAD descriptor writeback fault");
            return false;
        }
        true
    }

    fn enter_dead(&mut self, dma: &dyn DmaBus, res_count: u16, now: VirtTime, reason: &str) {
        self.status |= status::DEAD;
        self.status &= !status::ACTIVE;
        self.cur_offset = 0;
        self.waiting = false;
        let _ = self.write_status(dma, res_count, self.status | status::ACTIVE);
        if self
            .trace
            .is_enabled(TraceSubsystem::DBDMA, TraceLevel::Warn)
        {
            self.trace.record(
                now,
                None,
                TraceSubsystem::DBDMA,
                TraceLevel::Warn,
                TraceKind::Text(format!(
                    "ch{} DEAD ({reason}) at {:#010X}",
                    self.channel_id, self.command_ptr_lo
                )),
            );
        }
        self.raise_irq(now);
    }

    fn raise_irq(&self, now: VirtTime) {
        if let Some(ref irq) = self.irq {
            irq.pulse(self.irq_id);
        }
        if self
            .trace
            .is_enabled(TraceSubsystem::DBDMA, TraceLevel::Trace)
        {
            self.trace.record(
                now,
                None,
                TraceSubsystem::DBDMA,
                TraceLevel::Trace,
                TraceKind::Text(format!("ch{} pulse irq{}", self.channel_id, self.irq_id.0)),
            );
        }
    }
}

impl Snapshotable for DbdmaChannel {
    fn snapshot_id(&self) -> &'static str {
        "dma.dbdma.channel"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.channel_id)?;
        writer.write_u16(self.status)?;
        writer.write_u32(self.command_ptr_hi)?;
        writer.write_u32(self.command_ptr_lo)?;
        writer.write_u32(self.interrupt_select)?;
        writer.write_u32(self.branch_select)?;
        writer.write_u32(self.wait_select)?;
        writer.write_u32(self.transfer_modes)?;
        writer.write_u32(self.data2_ptr_hi)?;
        writer.write_u32(self.data2_ptr_lo)?;
        writer.write_u32(self.address_hi)?;
        writer.write_u16(self.cur_offset)?;
        writer.write_bool(self.waiting)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        let saved_id = reader.read_u8()?;
        if saved_id != self.channel_id {
            return Err(SnapshotError::CorruptData("dbdma channel id mismatch"));
        }
        self.status = reader.read_u16()?;
        self.command_ptr_hi = reader.read_u32()?;
        self.command_ptr_lo = reader.read_u32()?;
        self.interrupt_select = reader.read_u32()?;
        self.branch_select = reader.read_u32()?;
        self.wait_select = reader.read_u32()?;
        self.transfer_modes = reader.read_u32()?;
        self.data2_ptr_hi = reader.read_u32()?;
        self.data2_ptr_lo = reader.read_u32()?;
        self.address_hi = reader.read_u32()?;
        self.cur_offset = reader.read_u16()?;
        self.waiting = reader.read_bool()?;
        Ok(())
    }
}

/// Multi-channel DBDMA register bank mapping `N` channels across `0..N * 0x100`.
pub struct DbdmaController {
    channels: Vec<DbdmaChannel>,
}

impl DbdmaController {
    /// Builds a controller from preconfigured [`DbdmaChannel`] instances ordered by aperture index.
    pub fn with_channels(channels: Vec<DbdmaChannel>) -> Self {
        Self { channels }
    }

    pub fn channel_count(&self) -> usize {
        self.channels.len()
    }

    pub fn channel(&self, index: usize) -> Option<&DbdmaChannel> {
        self.channels.get(index)
    }

    pub fn channel_mut(&mut self, index: usize) -> Option<&mut DbdmaChannel> {
        self.channels.get_mut(index)
    }

    pub fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        for ch in &mut self.channels {
            ch.set_trace(Arc::clone(&trace));
        }
    }

    pub fn reset(&mut self) {
        for ch in &mut self.channels {
            ch.reset();
        }
    }

    /// Reads a register relative to the start of the DBDMA MMIO bank (e.g. Heathrow `0x08000`).
    pub fn read(&self, offset: u64, size: AccessSize) -> BusResult<u64> {
        let idx = (offset / CHANNEL_STRIDE) as usize;
        let reg_off = offset % CHANNEL_STRIDE;
        let Some(ch) = self.channels.get(idx) else {
            return Ok(0);
        };
        ch.read_reg(reg_off, size)
    }

    /// Writes a register relative to the start of the DBDMA MMIO bank, returning the written
    /// channel index so the enclosing ASIC can immediately step the attached peripheral target.
    pub fn write(&mut self, offset: u64, size: AccessSize, value: u64) -> BusResult<Option<usize>> {
        let idx = (offset / CHANNEL_STRIDE) as usize;
        let reg_off = offset % CHANNEL_STRIDE;
        let Some(ch) = self.channels.get_mut(idx) else {
            return Ok(None);
        };
        ch.write_reg(reg_off, size, value)?;
        Ok(Some(idx))
    }
}

impl Snapshotable for DbdmaController {
    fn snapshot_id(&self) -> &'static str {
        "dma.dbdma.controller"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.channels.len() as u32)?;
        for ch in &self.channels {
            writer.write_u32(ch.snapshot_version())?;
            ch.save_state(writer)?;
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
        let count = reader.read_u32()? as usize;
        if count != self.channels.len() {
            return Err(SnapshotError::CorruptData("dbdma channel count mismatch"));
        }
        for ch in &mut self.channels {
            let ch_ver = reader.read_u32()?;
            ch.load_state(ch_ver, reader)?;
        }
        Ok(())
    }
}

enum StreamStep {
    Done(u16),
    Stalled(bool),
    Fault,
}

#[inline]
const fn eval_select(status_low: u8, select_reg: u32) -> bool {
    let mask = ((select_reg >> 16) & 0xFF) as u8;
    let value = (select_reg & 0xFF) as u8;
    (status_low & mask) == (value & mask)
}

#[inline]
const fn eval_cond(code: u8, cond_bit: bool) -> bool {
    match code & 0x3 {
        cond::NEVER => false,
        cond::IF_TRUE => cond_bit,
        cond::IF_FALSE => !cond_bit,
        cond::ALWAYS => true,
        _ => unreachable!(),
    }
}

/// Maps `STORE_QUAD`/`LOAD_QUAD` `reqCount[2:0]` to effective size and aligned address
/// (`CHRPIO Table 345`).
const fn quad_size_and_addr(req_count: u16, addr: u32) -> (AccessSize, u32) {
    let rc = req_count & 0x7;
    if (rc & 0x4) != 0 {
        (AccessSize::U32, addr & !3)
    } else if (rc & 0x2) != 0 {
        (AccessSize::U16, addr & !1)
    } else {
        (AccessSize::U8, addr)
    }
}

fn extract_le_lane(word: u32, offset: u64, size: AccessSize) -> BusResult<u64> {
    let lane = (offset & 3) as u32;
    let width = size.byte_len() as u32;
    if lane + width > 4 {
        return Err(BusFault::TransferError);
    }
    let shift = lane * 8;
    Ok((u64::from(word) >> shift) & size.mask())
}

fn merge_le_lane(cur: u32, offset: u64, size: AccessSize, value: u64) -> BusResult<u32> {
    let lane = (offset & 3) as u32;
    let width = size.byte_len() as u32;
    if lane + width > 4 {
        return Err(BusFault::TransferError);
    }
    let shift = lane * 8;
    let mask = (size.mask() as u32) << shift;
    Ok((cur & !mask) | (((value as u32) << shift) & mask))
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;
    use std::sync::Mutex;

    use super::*;

    struct TestRam(Mutex<Vec<u8>>);

    impl TestRam {
        fn new(size: usize) -> Self {
            Self(Mutex::new(vec![0; size]))
        }

        #[allow(clippy::too_many_arguments)]
        fn write_desc(
            &self,
            addr: u32,
            cmd_op: u8,
            key_val: u8,
            i: u8,
            b: u8,
            w: u8,
            req_count: u16,
            buf_addr: u32,
            cmd_dep: u32,
        ) {
            let command = (u16::from(cmd_op & 0xF) << 12)
                | (u16::from(key_val & 0x7) << 8)
                | (u16::from(i & 0x3) << 4)
                | (u16::from(b & 0x3) << 2)
                | u16::from(w & 0x3);
            let mut raw = [0u8; 16];
            raw[0..2].copy_from_slice(&req_count.to_le_bytes());
            raw[2..4].copy_from_slice(&command.to_le_bytes());
            raw[4..8].copy_from_slice(&buf_addr.to_le_bytes());
            raw[8..12].copy_from_slice(&cmd_dep.to_le_bytes());
            self.write_bytes(PhysAddr::from_u32(addr), &raw).unwrap();
        }

        fn read_desc_status(&self, addr: u32) -> (u16, u16) {
            let mut raw = [0u8; 4];
            self.read_bytes(PhysAddr::from_u32(addr + 12), &mut raw)
                .unwrap();
            let res_count = u16::from_le_bytes([raw[0], raw[1]]);
            let xfer_status = u16::from_le_bytes([raw[2], raw[3]]);
            (res_count, xfer_status)
        }
    }

    impl DmaBus for TestRam {
        fn read_bytes(&self, addr: PhysAddr, dst: &mut [u8]) -> BusResult<()> {
            let mem = self.0.lock().unwrap();
            let start = addr.raw() as usize;
            let end = start.checked_add(dst.len()).ok_or(BusFault::Unmapped)?;
            let slice = mem.get(start..end).ok_or(BusFault::Unmapped)?;
            dst.copy_from_slice(slice);
            Ok(())
        }

        fn write_bytes(&self, addr: PhysAddr, src: &[u8]) -> BusResult<()> {
            let mut mem = self.0.lock().unwrap();
            let start = addr.raw() as usize;
            let end = start.checked_add(src.len()).ok_or(BusFault::Unmapped)?;
            let slice = mem.get_mut(start..end).ok_or(BusFault::Unmapped)?;
            slice.copy_from_slice(src);
            Ok(())
        }
    }

    #[derive(Default)]
    struct TestIrq {
        pulses: Mutex<Vec<IrqId>>,
    }

    impl IrqSink for TestIrq {
        fn set_level(&self, _irq: IrqId, _high: bool) {}
        fn pulse(&self, irq: IrqId) {
            self.pulses.lock().unwrap().push(irq);
        }
    }

    #[derive(Default)]
    struct FifoTarget {
        rx: VecDeque<u8>,
        tx: Vec<u8>,
        end_on_short: bool,
        status_bits: Option<(u8, u8)>,
    }

    impl DbdmaTarget for FifoTarget {
        fn dma_read(&mut self, _key: u8, buf: &mut [u8], _is_last: bool) -> DbdmaStreamResult {
            if self.rx.is_empty() {
                return DbdmaStreamResult::Stalled;
            }
            let n = buf.len().min(self.rx.len());
            for slot in &mut buf[..n] {
                *slot = self.rx.pop_front().unwrap();
            }
            DbdmaStreamResult::Progress {
                transferred: n,
                end_of_record: self.end_on_short && n < buf.len(),
            }
        }

        fn dma_write(&mut self, _key: u8, buf: &[u8], _is_last: bool) -> DbdmaStreamResult {
            self.tx.extend_from_slice(buf);
            DbdmaStreamResult::Progress {
                transferred: buf.len(),
                end_of_record: false,
            }
        }

        fn device_status_bits(&self) -> Option<(u8, u8)> {
            self.status_bits
        }
    }

    fn ctrl_word(mask: u16, data: u16) -> u64 {
        u64::from((u32::from(mask) << 16) | u32::from(data))
    }

    #[test]
    fn scatter_gather_input_output_stop_wake_and_short_transfer() {
        let ram = TestRam::new(0x4000);
        let irq = Arc::new(TestIrq::default());
        let mut ch = DbdmaChannel::new(11, Some(irq.clone()), IrqId(2));
        let mut dev = FifoTarget::default();

        // Populate source buffers in RAM for OUTPUT_MORE (4 B) + OUTPUT_LAST (4 B).
        ram.write_bytes(PhysAddr::from_u32(0x1000), b"RUST")
            .unwrap();
        ram.write_bytes(PhysAddr::from_u32(0x1100), b"YPPC")
            .unwrap();

        // Descriptor ring at 0x0100:
        //   0x0100: OUTPUT_MORE 4B from 0x1000
        //   0x0110: OUTPUT_LAST 4B from 0x1100 (interrupt always)
        //   0x0120: STOP
        ram.write_desc(
            0x0100,
            cmd::OUTPUT_MORE,
            key::STREAM0,
            cond::NEVER,
            cond::NEVER,
            cond::NEVER,
            4,
            0x1000,
            0,
        );
        ram.write_desc(
            0x0110,
            cmd::OUTPUT_LAST,
            key::STREAM0,
            cond::ALWAYS,
            cond::NEVER,
            cond::NEVER,
            4,
            0x1100,
            0,
        );
        ram.write_desc(
            0x0120,
            cmd::STOP,
            0,
            cond::NEVER,
            cond::NEVER,
            cond::NEVER,
            0,
            0,
            0,
        );

        // CommandPtrLo enforces 16-byte alignment and rejects writes while active.
        ch.write_reg(reg::COMMAND_PTR_LO, AccessSize::U32, 0x010F)
            .unwrap();
        assert_eq!(ch.command_ptr_lo(), 0x0100);

        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::RUN | status::WAKE, status::RUN | status::WAKE),
        )
        .unwrap();
        assert!(ch.is_run());
        assert!(ch.is_active());

        // Writing CommandPtrLo while RUN=1 must be ignored.
        ch.write_reg(reg::COMMAND_PTR_LO, AccessSize::U32, 0x0200)
            .unwrap();
        assert_eq!(ch.command_ptr_lo(), 0x0100);

        assert!(ch.step(&ram, &mut dev, VirtTime::from_nanos(100)));
        assert_eq!(dev.tx, b"RUSTYPPC");
        assert!(ch.is_run());
        assert!(!ch.is_active()); // Stopped at 0x0120
        assert_eq!(ch.command_ptr_lo(), 0x0120);
        assert_eq!(*irq.pulses.lock().unwrap(), vec![IrqId(2)]);

        let (res0, xfer0) = ram.read_desc_status(0x0100);
        let (res1, xfer1) = ram.read_desc_status(0x0110);
        assert_eq!(res0, 0);
        assert_ne!(xfer0 & status::ACTIVE, 0);
        assert_eq!(res1, 0);
        assert_ne!(xfer1 & status::ACTIVE, 0);

        // Dynamically append INPUT_LAST (16 B requested, device supplies 5 B short record) + STOP,
        // overwriting 0x0120 STOP and pulsing WAKE.
        dev.rx.extend(b"HELLO");
        dev.end_on_short = true;
        ram.write_desc(
            0x0120,
            cmd::INPUT_LAST,
            key::STREAM0,
            cond::NEVER,
            cond::NEVER,
            cond::NEVER,
            16,
            0x1200,
            0,
        );
        ram.write_desc(
            0x0130,
            cmd::STOP,
            0,
            cond::NEVER,
            cond::NEVER,
            cond::NEVER,
            0,
            0,
            0,
        );
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::WAKE, status::WAKE),
        )
        .unwrap();
        assert!(ch.is_active());
        assert!(ch.step(&ram, &mut dev, VirtTime::from_nanos(200)));

        let mut got = [0u8; 5];
        ram.read_bytes(PhysAddr::from_u32(0x1200), &mut got)
            .unwrap();
        assert_eq!(&got, b"HELLO");
        let (res2, xfer2) = ram.read_desc_status(0x0120);
        assert_eq!(res2, 11); // 16 - 5 residual bytes
        assert_ne!(xfer2 & status::ACTIVE, 0);
        assert_eq!(ch.command_ptr_lo(), 0x0130);
    }

    #[test]
    fn store_load_quad_conditional_branch_wait_flush_and_dead_recovery() {
        let ram = TestRam::new(0x4000);
        let irq = Arc::new(TestIrq::default());
        let mut ch = DbdmaChannel::new(0, Some(irq.clone()), IrqId(0));
        let mut dev = FifoTarget::default();

        // 0x0200: STORE_QUAD KEY_REGS -> BranchSelect (offset 0x14) = mask 0x01, val 0x01
        // 0x0210: STORE_QUAD KEY_SYSTEM -> RAM 0x2000 = 0x1234_5678
        // 0x0220: LOAD_QUAD  KEY_SYSTEM <- RAM 0x2000 (writes back to 0x0228)
        // 0x0230: NOP with WAIT(IF_FALSE on S0=1) and BRANCH(IF_TRUE on S0=1 -> 0x0250)
        // 0x0240: STOP (skipped when branch taken)
        // 0x0250: STOP
        ram.write_desc(
            0x0200,
            cmd::STORE_QUAD,
            key::REGS,
            cond::NEVER,
            cond::NEVER,
            cond::NEVER,
            4,
            reg::BRANCH_SELECT as u32,
            0x0001_0001,
        );
        ram.write_desc(
            0x0210,
            cmd::STORE_QUAD,
            key::SYSTEM,
            cond::NEVER,
            cond::NEVER,
            cond::NEVER,
            4,
            0x2000,
            0x1234_5678,
        );
        ram.write_desc(
            0x0220,
            cmd::LOAD_QUAD,
            key::SYSTEM,
            cond::NEVER,
            cond::NEVER,
            cond::NEVER,
            4,
            0x2000,
            0,
        );
        ram.write_desc(
            0x0230,
            cmd::NOP,
            0,
            cond::NEVER,
            cond::IF_TRUE,
            cond::IF_FALSE,
            0,
            0,
            0x0250,
        );
        ram.write_desc(0x0240, cmd::STOP, 0, 0, 0, 0, 0, 0, 0);
        ram.write_desc(0x0250, cmd::STOP, 0, 0, 0, 0, 0, 0, 0);

        // WaitSelect: mask 0x01, value 0x01 (cond is false while S0=0, so IF_FALSE waits).
        ch.write_reg(reg::WAIT_SELECT, AccessSize::U32, 0x0001_0001)
            .unwrap();
        ch.write_reg(reg::COMMAND_PTR_LO, AccessSize::U32, 0x0200)
            .unwrap();
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::RUN, status::RUN),
        )
        .unwrap();

        // Advances through 0x0200, 0x0210, 0x0220 and suspends on WAIT at 0x0230.
        assert!(ch.step(&ram, &mut dev, VirtTime::from_nanos(10)));
        assert_eq!(ch.command_ptr_lo(), 0x0230);
        assert!(ch.is_active());

        // Verify STORE_QUAD + LOAD_QUAD effects.
        assert_eq!(
            ch.read_reg(reg::BRANCH_SELECT, AccessSize::U32).unwrap(),
            0x0001_0001
        );
        let mut loaded_bytes = [0u8; 4];
        ram.read_bytes(PhysAddr::from_u32(0x0228), &mut loaded_bytes)
            .unwrap();
        assert_eq!(u32::from_le_bytes(loaded_bytes), 0x1234_5678);

        // Set S0 = 1 -> WAIT clears, BRANCH(IF_TRUE) jumps to 0x0250 with BT set in xferStatus.
        ch.write_reg(reg::CHANNEL_CONTROL, AccessSize::U32, ctrl_word(0x01, 0x01))
            .unwrap();
        assert!(ch.step(&ram, &mut dev, VirtTime::from_nanos(20)));
        assert_eq!(ch.command_ptr_lo(), 0x0250);
        assert!(!ch.is_active());
        let (_, xfer_nop) = ram.read_desc_status(0x0230);
        assert_ne!(xfer_nop & status::BT, 0);

        // Partial INPUT + FLUSH writes FLUSH bit and remaining count.
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::RUN, 0),
        )
        .unwrap();
        dev.rx.extend(b"AB");
        dev.end_on_short = false;
        ram.write_desc(0x0300, cmd::INPUT_LAST, key::STREAM0, 0, 0, 0, 8, 0x2100, 0);
        ram.write_desc(0x0310, cmd::STOP, 0, 0, 0, 0, 0, 0, 0);
        ch.write_reg(reg::COMMAND_PTR_LO, AccessSize::U32, 0x0300)
            .unwrap();
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::RUN, status::RUN),
        )
        .unwrap();
        assert!(ch.step(&ram, &mut dev, VirtTime::from_nanos(30)));
        assert!(ch.is_active()); // Waiting for remaining 6 bytes

        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::FLUSH, status::FLUSH),
        )
        .unwrap();
        assert!(ch.step(&ram, &mut dev, VirtTime::from_nanos(40)));
        assert_eq!(ch.status() & status::FLUSH, 0);
        let (res_flush, xfer_flush) = ram.read_desc_status(0x0300);
        assert_eq!(res_flush, 6);
        assert_ne!(xfer_flush & status::FLUSH, 0);

        // Bus fault transitions channel to DEAD, clears ACTIVE, pulses IRQ, and clears on RUN=0.
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::RUN, 0),
        )
        .unwrap();
        ch.write_reg(reg::COMMAND_PTR_LO, AccessSize::U32, 0x00FF_0000)
            .unwrap();
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::RUN, status::RUN),
        )
        .unwrap();
        assert!(ch.step(&ram, &mut dev, VirtTime::from_nanos(50)));
        assert_ne!(ch.status() & status::DEAD, 0);
        assert!(!ch.is_active());
        assert_eq!(*irq.pulses.lock().unwrap(), vec![IrqId(0)]);

        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::RUN, 0),
        )
        .unwrap();
        assert_eq!(ch.status() & status::DEAD, 0);
    }

    #[test]
    fn controller_routes_channels_and_roundtrips_snapshot() {
        struct MemSnap {
            data: Vec<u8>,
            pos: usize,
        }
        impl SnapshotWriter for MemSnap {
            fn write_bool(&mut self, v: bool) -> SnapshotResult<()> {
                self.write_u8(u8::from(v))
            }
            fn write_u8(&mut self, v: u8) -> SnapshotResult<()> {
                self.data.push(v);
                Ok(())
            }
            fn write_u16(&mut self, v: u16) -> SnapshotResult<()> {
                self.data.extend_from_slice(&v.to_le_bytes());
                Ok(())
            }
            fn write_u32(&mut self, v: u32) -> SnapshotResult<()> {
                self.data.extend_from_slice(&v.to_le_bytes());
                Ok(())
            }
            fn write_u64(&mut self, v: u64) -> SnapshotResult<()> {
                self.data.extend_from_slice(&v.to_le_bytes());
                Ok(())
            }
            fn write_i64(&mut self, v: i64) -> SnapshotResult<()> {
                self.data.extend_from_slice(&v.to_le_bytes());
                Ok(())
            }
            fn write_bytes(&mut self, d: &[u8]) -> SnapshotResult<()> {
                self.write_u32(d.len() as u32)?;
                self.data.extend_from_slice(d);
                Ok(())
            }
        }
        impl SnapshotReader for MemSnap {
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
                Ok(u64::from_le_bytes(b) as i64)
            }
            fn read_exact(&mut self, dst: &mut [u8]) -> SnapshotResult<()> {
                let end = self.pos + dst.len();
                let s = self
                    .data
                    .get(self.pos..end)
                    .ok_or(SnapshotError::UnexpectedEof)?;
                dst.copy_from_slice(s);
                self.pos = end;
                Ok(())
            }
            fn read_bytes(&mut self) -> SnapshotResult<Vec<u8>> {
                let len = self.read_u32()? as usize;
                let mut out = vec![0u8; len];
                self.read_exact(&mut out)?;
                Ok(out)
            }
        }

        let make_ctrl = || {
            let channels = (0..16u8)
                .map(|id| DbdmaChannel::new(id, None, IrqId(u16::from(id))))
                .collect();
            DbdmaController::with_channels(channels)
        };

        let mut src = make_ctrl();
        // Configure channel 11 (IDE0 at 0x0B00) and channel 12 (IDE1 at 0x0C00).
        assert_eq!(
            src.write(0x0B00 + reg::COMMAND_PTR_LO, AccessSize::U32, 0x0010_2030)
                .unwrap(),
            Some(11)
        );
        assert_eq!(
            src.write(0x0C00 + reg::BRANCH_SELECT, AccessSize::U32, 0x00AA_0055)
                .unwrap(),
            Some(12)
        );

        let mut snap = MemSnap {
            data: Vec::new(),
            pos: 0,
        };
        src.save_state(&mut snap).unwrap();

        let mut dst = make_ctrl();
        dst.load_state(1, &mut snap).unwrap();
        assert_eq!(
            dst.read(0x0B00 + reg::COMMAND_PTR_LO, AccessSize::U32)
                .unwrap(),
            0x0010_2030
        );
        assert_eq!(
            dst.read(0x0C00 + reg::BRANCH_SELECT, AccessSize::U32)
                .unwrap(),
            0x00AA_0055
        );
    }

    #[test]
    fn command_ptr_reload_allowed_when_stopped_but_blocked_while_active() {
        let ram = TestRam::new(0x4000);
        let mut ch = DbdmaChannel::new(11, None, IrqId(2));

        // Ring 1 at 0x0100: INPUT_LAST (4 bytes -> 0x1000) then STOP.
        ram.write_desc(
            0x0100,
            cmd::INPUT_LAST,
            key::STREAM0,
            cond::NEVER,
            cond::NEVER,
            cond::NEVER,
            4,
            0x1000,
            0,
        );
        ram.write_desc(0x0110, cmd::STOP, 0, 0, 0, 0, 0, 0, 0);

        // Ring 2 at 0x0200: INPUT_LAST (4 bytes -> 0x1100) then STOP.
        ram.write_desc(
            0x0200,
            cmd::INPUT_LAST,
            key::STREAM0,
            cond::NEVER,
            cond::NEVER,
            cond::NEVER,
            4,
            0x1100,
            0,
        );
        ram.write_desc(0x0210, cmd::STOP, 0, 0, 0, 0, 0, 0, 0);

        let mut target = FifoTarget::default();
        // Provide only 2 of 4 bytes initially so the channel stays ACTIVE=1 mid-descriptor.
        target.rx.extend([0x11, 0x22]);

        ch.write_reg(reg::COMMAND_PTR_LO, AccessSize::U32, 0x0100)
            .unwrap();
        let set_run = (u32::from(status::RUN) << 16) | u32::from(status::RUN);
        ch.write_reg(reg::CHANNEL_CONTROL, AccessSize::U32, u64::from(set_run))
            .unwrap();

        // While ACTIVE=1 (mid-transfer stall), CommandPtrLo writes are ignored.
        ch.step(&ram, &mut target, VirtTime::ZERO);
        assert_ne!(ch.status() & status::ACTIVE, 0);
        ch.write_reg(reg::COMMAND_PTR_LO, AccessSize::U32, 0x0200)
            .unwrap();
        assert_eq!(
            ch.read_reg(reg::COMMAND_PTR_LO, AccessSize::U32).unwrap(),
            0x0100
        );

        // Feed remaining 2 bytes for Ring 1 -> STOP leaves RUN=1, ACTIVE=0.
        target.rx.extend([0x33, 0x44]);
        ch.step(&ram, &mut target, VirtTime::ZERO);
        assert_ne!(ch.status() & status::RUN, 0);
        assert_eq!(ch.status() & status::ACTIVE, 0);

        // Reload CommandPtrLo while RUN=1 and ACTIVE=0, then WAKE to execute Ring 2.
        ch.write_reg(reg::COMMAND_PTR_LO, AccessSize::U32, 0x0200)
            .unwrap();
        assert_eq!(
            ch.read_reg(reg::COMMAND_PTR_LO, AccessSize::U32).unwrap(),
            0x0200
        );
        target.rx.extend([0x55, 0x66, 0x77, 0x88]);
        let set_wake = (u32::from(status::WAKE) << 16) | u32::from(status::WAKE);
        ch.write_reg(reg::CHANNEL_CONTROL, AccessSize::U32, u64::from(set_wake))
            .unwrap();
        ch.step(&ram, &mut target, VirtTime::ZERO);

        let mut got1 = [0u8; 4];
        let mut got2 = [0u8; 4];
        ram.read_bytes(PhysAddr::from_u32(0x1000), &mut got1)
            .unwrap();
        ram.read_bytes(PhysAddr::from_u32(0x1100), &mut got2)
            .unwrap();
        assert_eq!(got1, [0x11, 0x22, 0x33, 0x44]);
        assert_eq!(got2, [0x55, 0x66, 0x77, 0x88]);
    }

    #[test]
    fn stop_with_flush_clears_flush_immediately() {
        let mut ch = DbdmaChannel::new(8, None, IrqId(8));
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::RUN, status::RUN),
        )
        .unwrap();
        assert_ne!(ch.status() & (status::RUN | status::ACTIVE), 0);

        // `IODBDMAStop` clears RUN while asserting FLUSH (0xA000_2000) and polls until
        // both ACTIVE and FLUSH read 0.
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::RUN | status::FLUSH, status::FLUSH),
        )
        .unwrap();
        assert_eq!(
            ch.status() & (status::RUN | status::ACTIVE | status::FLUSH),
            0
        );

        // Asserting FLUSH while stopped (RUN=0) must also not leave FLUSH latched.
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::FLUSH, status::FLUSH),
        )
        .unwrap();
        assert_eq!(ch.status() & status::FLUSH, 0);
    }

    #[test]
    fn flush_on_active_zero_byte_input_descriptor_writes_status_and_res_count() {
        let ram = TestRam::new(0x1000);
        // Arm an `INPUT_MORE` descriptor with reqCount = 0x0300 and cleared xferStatus/resCount.
        ram.write_desc(0x0100, cmd::INPUT_MORE, 0, 0, 0, 0, 0x0300, 0x0400, 0);

        let mut ch = DbdmaChannel::new(7, None, IrqId(7));
        ch.write_reg(reg::COMMAND_PTR_LO, AccessSize::U32, 0x0100)
            .unwrap();
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::RUN, status::RUN),
        )
        .unwrap();

        // Software asserts FLUSH before any device bytes arrive (`cur_offset == 0`).
        ch.write_reg(
            reg::CHANNEL_CONTROL,
            AccessSize::U32,
            ctrl_word(status::FLUSH, status::FLUSH),
        )
        .unwrap();
        assert!(ch.flush(&ram));
        assert_eq!(ch.status() & status::FLUSH, 0);

        // Hardware must have written back `resCount = reqCount` and `xferStatus | ACTIVE | FLUSH`.
        let (res_count, xfer_status) = ram.read_desc_status(0x0100);
        assert_eq!(res_count, 0x0300);
        assert_ne!(xfer_status & status::ACTIVE, 0);
        assert_ne!(xfer_status & status::FLUSH, 0);
    }
}
