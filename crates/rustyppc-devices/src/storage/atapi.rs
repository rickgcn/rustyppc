//! ATAPI CD-ROM device model (`ATA4` / `SFF-8020i` / `MMC`, 2048-byte sectors, PIO and DBDMA).
//!
//! Implements the ATA packet task-file wrapper and SCSI/MMC command set expected by Apple Open
//! Firmware and Classic Mac OS optical disc drivers, including runtime media insertion/ejection
//! and guest-initiated software eject via `START STOP UNIT`.

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::storage::BlockBackend;
use crate::storage::ata::{
    TaskFile, TransferDir, TransferPhase, decode_phase, encode_phase, error,
    finalize_identify_checksum, status, write_ata_string,
};

/// Standard CD-ROM user data sector size in bytes (ISO-9660 / HFS Mode 1).
pub const ATAPI_SECTOR_SIZE: usize = 2048;

/// Maximum bytes allocated for a single `READ(10)`/`READ(12)`/`READ CD` command (64 MiB guard).
const MAX_READ_TRANSFER_BYTES: usize = 64 * 1024 * 1024;

/// MMC-3 Media Event codes reported by `GET EVENT STATUS NOTIFICATION` (`0x4A`, class `0x04`).
mod media_event {
    pub const NO_CHANGE: u8 = 0x00;
    pub const NEW_MEDIA: u8 = 0x02;
    pub const MEDIA_REMOVAL: u8 = 0x03;
    pub const MEDIA_CHANGED: u8 = 0x04;
}

/// ATAPI Interrupt Reason register bits (mapped onto the ATA Sector Count register, `ATA4 §7.14`).
pub mod ireason {
    /// Command/Data bit: `1` = command packet or status phase, `0` = data transfer.
    pub const COD: u8 = 0x01;
    /// Input/Output direction bit: `1` = device to host, `0` = host to device.
    pub const IO: u8 = 0x02;
}

/// SCSI/MMC sense keys reported via `REQUEST SENSE` and the ATAPI Error register upper nibble.
mod sense {
    pub const NO_SENSE: u8 = 0x00;
    pub const NOT_READY: u8 = 0x02;
    pub const MEDIUM_ERROR: u8 = 0x03;
    pub const ILLEGAL_REQUEST: u8 = 0x05;
    pub const UNIT_ATTENTION: u8 = 0x06;
}

/// Internal packet state machine phase inside [`AtapiCdrom`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PacketPhase {
    Idle,
    /// Waiting for the host to write the 12-byte ATAPI command packet (`CDB`).
    WaitingPacket,
    /// Returning `IDENTIFY PACKET DEVICE` (`0xA1`) 512-byte ATA PIO data (no trailing status IRQ).
    IdentifyDataIn,
    /// Returning response data over PIO in chunks bounded by `byte_count_limit`.
    PioDataIn,
    /// Returning response data over a DBDMA `INPUT` stream.
    DmaDataIn,
}

impl PacketPhase {
    const fn encode(self) -> u8 {
        match self {
            Self::Idle => 0,
            Self::WaitingPacket => 1,
            Self::PioDataIn => 2,
            Self::DmaDataIn => 3,
            Self::IdentifyDataIn => 4,
        }
    }

    fn decode(tag: u8) -> SnapshotResult<Self> {
        match tag {
            0 => Ok(Self::Idle),
            1 => Ok(Self::WaitingPacket),
            2 => Ok(Self::PioDataIn),
            3 => Ok(Self::DmaDataIn),
            4 => Ok(Self::IdentifyDataIn),
            _ => Err(SnapshotError::CorruptData("invalid ATAPI packet phase tag")),
        }
    }
}

/// ATAPI CD-ROM drive backed by an optional removable [`BlockBackend`].
pub struct AtapiCdrom {
    backend: Option<Box<dyn BlockBackend>>,
    vendor: String,
    model: String,
    revision: String,
    tf: TaskFile,
    active_mwdma: u8,
    phase: TransferPhase,
    packet_phase: PacketPhase,
    cdb_buf: [u8; 12],
    cdb_pos: usize,
    data_buf: Vec<u8>,
    data_pos: usize,
    chunk_end: usize,
    byte_count_limit: usize,
    dma_enabled: bool,
    sense_key: u8,
    asc: u8,
    ascq: u8,
    unit_attention: bool,
    pending_media_event: u8,
    prevent_removal: bool,
    guest_ejected: bool,
    irq_pending: bool,
    io_ops: u64,
}

impl AtapiCdrom {
    /// Creates an ATAPI CD-ROM drive with optional initially inserted disc image.
    pub fn new(backend: Option<Box<dyn BlockBackend>>) -> Self {
        let mut drive = Self {
            backend,
            vendor: "MATSHITA".to_string(),
            model: "CD-ROM CR-587".to_string(),
            revision: "1.0 ".to_string(),
            tf: TaskFile::default(),
            active_mwdma: 2,
            phase: TransferPhase::None,
            packet_phase: PacketPhase::Idle,
            cdb_buf: [0; 12],
            cdb_pos: 0,
            data_buf: Vec::new(),
            data_pos: 0,
            chunk_end: 0,
            byte_count_limit: 0xFFFE,
            dma_enabled: false,
            sense_key: sense::NO_SENSE,
            asc: 0,
            ascq: 0,
            unit_attention: false,
            pending_media_event: media_event::NO_CHANGE,
            prevent_removal: false,
            guest_ejected: false,
            irq_pending: false,
            io_ops: 0,
        };
        drive.set_atapi_signature(0);
        drive
    }

    /// Inserts or replaces the optical medium, raising `UNIT ATTENTION` for the next guest command.
    pub fn insert_media(&mut self, backend: Box<dyn BlockBackend>) {
        let had_media = self.backend.is_some();
        self.backend = Some(backend);
        self.unit_attention = true;
        self.guest_ejected = false;
        self.pending_media_event = if had_media {
            media_event::MEDIA_CHANGED
        } else {
            media_event::NEW_MEDIA
        };
    }

    /// Ejects any inserted optical medium from the host side (bypasses guest tray lock).
    pub fn eject_media(&mut self) {
        if self.backend.take().is_some() {
            self.unit_attention = true;
            self.pending_media_event = media_event::MEDIA_REMOVAL;
        }
        self.prevent_removal = false;
    }

    /// Returns `true` when an optical disc image is currently mounted in the drive.
    pub fn has_media(&self) -> bool {
        self.backend.is_some()
    }

    /// Returns `true` when the guest has locked the tray via `PREVENT ALLOW MEDIUM REMOVAL`.
    pub fn is_locked(&self) -> bool {
        self.prevent_removal
    }

    /// Consumes and returns `true` if the guest ejected the disc via `START STOP UNIT`.
    pub fn take_guest_ejected(&mut self) -> bool {
        std::mem::take(&mut self.guest_ejected)
    }

    /// Cumulative completed media read commands (used by UI activity indicators).
    pub fn io_ops(&self) -> u64 {
        self.io_ops
    }

    pub fn task_file(&self) -> &TaskFile {
        &self.tf
    }

    pub fn task_file_mut(&mut self) -> &mut TaskFile {
        &mut self.tf
    }

    pub fn phase(&self) -> TransferPhase {
        self.phase
    }

    pub fn irq_pending(&self) -> bool {
        self.irq_pending
    }

    pub fn clear_irq(&mut self) {
        self.irq_pending = false;
    }

    /// Resets the drive and loads the standard ATAPI reset signature (`0x14`/`0xEB`).
    pub fn reset(&mut self, dev_index: u8) {
        self.clear_transfer();
        self.pending_media_event = media_event::NO_CHANGE;
        self.prevent_removal = false;
        self.sense_key = sense::NO_SENSE;
        self.asc = 0;
        self.ascq = 0;
        self.irq_pending = false;
        self.set_atapi_signature(dev_index);
    }

    fn set_atapi_signature(&mut self, dev_index: u8) {
        self.tf.error = 0x01;
        self.tf.sector_count = 0x01;
        self.tf.sector_number = 0x01;
        self.tf.cyl_low = 0x14;
        self.tf.cyl_high = 0xEB;
        self.tf.device_head = (dev_index & 1) << 4;
        // Per ATA/ATAPI-4 §8.9, ATAPI devices clear DRDY on reset/DEVICE RESET.
        self.tf.status = 0x00;
    }

    fn clear_transfer(&mut self) {
        self.phase = TransferPhase::None;
        self.packet_phase = PacketPhase::Idle;
        self.cdb_pos = 0;
        self.data_buf.clear();
        self.data_pos = 0;
        self.chunk_end = 0;
        self.dma_enabled = false;
    }

    /// Dispatches an ATA task-file command written to the Command register.
    pub fn execute_command(&mut self, cmd: u8) {
        self.irq_pending = false;
        self.clear_transfer();

        match cmd {
            // DEVICE RESET
            0x08 => {
                let dev = (self.tf.device_head >> 4) & 1;
                self.reset(dev);
            }
            // EXECUTE DEVICE DIAGNOSTIC
            0x90 => {
                let dev = (self.tf.device_head >> 4) & 1;
                self.set_atapi_signature(dev);
                self.irq_pending = true;
            }
            // NOP
            0x00 => self.abort_ata_command(false),
            // IDENTIFY DEVICE (fixed ATA only -> abort while preserving ATAPI signature)
            0xEC => self.abort_ata_command(true),
            // IDENTIFY PACKET DEVICE
            0xA1 => {
                self.data_buf = self.build_identify_packet_block();
                self.data_pos = 0;
                self.chunk_end = self.data_buf.len();
                self.phase = TransferPhase::Pio(TransferDir::Read);
                self.packet_phase = PacketPhase::IdentifyDataIn;
                self.tf.error = 0;
                self.tf.sector_count = ireason::IO;
                self.tf.cyl_low = (self.chunk_end & 0xFF) as u8;
                self.tf.cyl_high = ((self.chunk_end >> 8) & 0xFF) as u8;
                self.tf.status = status::DRDY | status::DSC | status::DRQ;
                self.irq_pending = true;
            }
            // PACKET
            0xA0 => {
                self.dma_enabled = (self.tf.features & 0x01) != 0;
                let limit = (usize::from(self.tf.cyl_high) << 8) | usize::from(self.tf.cyl_low);
                self.byte_count_limit = if limit == 0 {
                    0xFFFE
                } else {
                    limit.max(2) & !1
                };
                self.cdb_buf = [0; 12];
                self.cdb_pos = 0;
                self.phase = TransferPhase::Pio(TransferDir::Write);
                self.packet_phase = PacketPhase::WaitingPacket;
                self.tf.error = 0;
                self.tf.sector_count = ireason::COD;
                self.tf.status = status::DRDY | status::DSC | status::DRQ;
                // Identify word 0 bits 6..5 = 00 (polling DRQ): no IRQ before packet write.
                self.irq_pending = false;
            }
            // SET FEATURES
            0xEF => self.cmd_set_features(),
            // CHECK POWER MODE
            0xE5 => {
                self.tf.sector_count = 0xFF;
                self.complete_ata_ok();
            }
            // STANDBY / IDLE / SLEEP
            0xE0..=0xE3 | 0xE6 => self.complete_ata_ok(),
            _ => self.abort_ata_command(false),
        }
    }

    /// Reads 1, 2, or 4 little-endian bytes from the ATAPI PIO data port.
    pub fn read_data(&mut self, byte_width: usize) -> u32 {
        if !matches!(
            self.packet_phase,
            PacketPhase::PioDataIn | PacketPhase::IdentifyDataIn
        ) {
            return 0;
        }
        let is_identify = self.packet_phase == PacketPhase::IdentifyDataIn;
        let width = byte_width.clamp(1, 4);
        let mut bytes = [0u8; 4];
        for slot in bytes.iter_mut().take(width) {
            if self.data_pos < self.chunk_end {
                *slot = self.data_buf[self.data_pos];
                self.data_pos += 1;
            }
        }
        if self.data_pos >= self.chunk_end {
            if is_identify {
                // `IDENTIFY PACKET DEVICE` (`0xA1`) is a single-sector ATA PIO Data-In command:
                // clear `DRQ` upon draining word 255 without raising a second status-phase IRQ.
                self.clear_transfer();
                self.tf.status = status::DRDY | status::DSC;
            } else if self.data_pos < self.data_buf.len() {
                self.arm_next_pio_chunk();
            } else {
                self.finish_packet_ok();
            }
        }
        u32::from_le_bytes(bytes)
    }

    /// Writes 1, 2, or 4 little-endian bytes to the ATAPI PIO data port (12-byte CDB entry).
    pub fn write_data(&mut self, byte_width: usize, value: u32) {
        if self.packet_phase != PacketPhase::WaitingPacket {
            return;
        }
        let width = byte_width.clamp(1, 4);
        let bytes = value.to_le_bytes();
        for &b in bytes.iter().take(width) {
            if self.cdb_pos < self.cdb_buf.len() {
                self.cdb_buf[self.cdb_pos] = b;
                self.cdb_pos += 1;
            }
        }
        if self.cdb_pos >= self.cdb_buf.len() {
            self.execute_cdb();
        }
    }

    /// Supplies up to `dst.len()` bytes to a DBDMA `INPUT` descriptor.
    ///
    /// Returns `Some((transferred, end_of_record))` when an ATAPI DMA read is active, or `None`
    /// when the drive is not currently in a DMA Data-In phase.
    pub fn dma_read(&mut self, dst: &mut [u8]) -> Option<(usize, bool)> {
        if self.packet_phase != PacketPhase::DmaDataIn {
            return None;
        }
        let remaining = self.data_buf.len().saturating_sub(self.data_pos);
        let count = dst.len().min(remaining);
        dst[..count].copy_from_slice(&self.data_buf[self.data_pos..self.data_pos + count]);
        self.data_pos += count;

        let done = self.data_pos >= self.data_buf.len();
        if done {
            self.finish_packet_ok();
        }
        Some((count, done))
    }

    /// ATAPI CD-ROM drives are read-only; DBDMA `OUTPUT` always stalls.
    pub fn dma_write(&mut self, _src: &[u8]) -> Option<(usize, bool)> {
        None
    }

    fn cmd_set_features(&mut self) {
        match self.tf.features {
            0x03 => {
                let mode = self.tf.sector_count;
                if (0x20..=0x22).contains(&mode) {
                    self.active_mwdma = mode - 0x20;
                    self.complete_ata_ok();
                } else if mode <= 0x0C {
                    self.complete_ata_ok();
                } else {
                    self.abort_ata_command(false);
                }
            }
            0x02 | 0x82 | 0x55 | 0xAA => self.complete_ata_ok(),
            _ => self.abort_ata_command(false),
        }
    }

    fn execute_cdb(&mut self) {
        let cdb = self.cdb_buf;
        let opcode = cdb[0];
        self.phase = TransferPhase::None;
        self.packet_phase = PacketPhase::Idle;
        self.data_buf.clear();
        self.data_pos = 0;
        self.chunk_end = 0;

        // `REQUEST SENSE`, `INQUIRY`, and `GET EVENT STATUS NOTIFICATION` never trigger UA.
        if self.unit_attention && !matches!(opcode, 0x03 | 0x12 | 0x4A) {
            self.unit_attention = false;
            self.fail_check_condition(sense::UNIT_ATTENTION, 0x28, 0x00);
            return;
        }

        match opcode {
            // TEST UNIT READY
            0x00 => {
                if self.backend.is_some() {
                    self.finish_packet_ok();
                } else {
                    self.fail_check_condition(sense::NOT_READY, 0x3A, 0x00);
                }
            }
            // REQUEST SENSE
            0x03 => {
                let alloc = usize::from(cdb[4]);
                let mut buf = vec![0u8; 18];
                buf[0] = 0x70; // Current errors, fixed format
                buf[2] = self.sense_key & 0x0F;
                buf[7] = 10; // Additional sense length
                buf[12] = self.asc;
                buf[13] = self.ascq;
                self.sense_key = sense::NO_SENSE;
                self.asc = 0;
                self.ascq = 0;
                buf.truncate(alloc);
                self.start_data_in(buf);
            }
            // INQUIRY
            0x12 => {
                let alloc = usize::from(cdb[4]);
                let mut buf = vec![0u8; 36];
                buf[0] = 0x05; // Peripheral Device Type: CD/DVD-ROM
                buf[1] = 0x80; // RMB = 1 (removable medium)
                buf[2] = 0x00; // ATAPI / ISO-ECMA-ANSI version
                buf[3] = 0x21; // ATAPI response data format
                buf[4] = 31; // Additional length
                copy_padded_ascii(&mut buf[8..16], &self.vendor);
                copy_padded_ascii(&mut buf[16..32], &self.model);
                copy_padded_ascii(&mut buf[32..36], &self.revision);
                buf.truncate(alloc);
                self.start_data_in(buf);
            }
            // MODE SENSE (6)
            0x1A => {
                let page = cdb[2] & 0x3F;
                let alloc = usize::from(cdb[4]);
                self.cmd_mode_sense(false, page, alloc);
            }
            // START STOP UNIT
            0x1B => {
                let loej = (cdb[4] & 0x02) != 0;
                let start = (cdb[4] & 0x01) != 0;
                if loej && !start {
                    if self.prevent_removal {
                        self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x53, 0x02);
                    } else {
                        if self.backend.take().is_some() {
                            self.guest_ejected = true;
                            self.pending_media_event = media_event::NO_CHANGE;
                        }
                        self.finish_packet_ok();
                    }
                } else {
                    self.finish_packet_ok();
                }
            }
            // PREVENT ALLOW MEDIUM REMOVAL
            0x1E => {
                self.prevent_removal = (cdb[4] & 0x01) != 0;
                self.finish_packet_ok();
            }
            // READ CAPACITY (10)
            0x25 => {
                let Some(sectors) = self.total_sectors() else {
                    self.fail_check_condition(sense::NOT_READY, 0x3A, 0x00);
                    return;
                };
                let last_lba = sectors.saturating_sub(1) as u32;
                let mut buf = Vec::with_capacity(8);
                buf.extend_from_slice(&last_lba.to_be_bytes());
                buf.extend_from_slice(&(ATAPI_SECTOR_SIZE as u32).to_be_bytes());
                self.start_data_in(buf);
            }
            // READ (10)
            0x28 => {
                let lba = u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]);
                let blocks = u32::from(u16::from_be_bytes([cdb[7], cdb[8]]));
                self.cmd_read_blocks(u64::from(lba), blocks);
            }
            // SEEK (10)
            0x2B => {
                let Some(sectors) = self.total_sectors() else {
                    self.fail_check_condition(sense::NOT_READY, 0x3A, 0x00);
                    return;
                };
                let lba = u64::from(u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]));
                if sectors == 0 || lba >= sectors {
                    self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x21, 0x00);
                } else {
                    self.finish_packet_ok();
                }
            }
            // READ TOC / PMA / ATIP
            0x43 => self.cmd_read_toc(&cdb),
            // GET CONFIGURATION
            0x46 => {
                let alloc = usize::from(u16::from_be_bytes([cdb[7], cdb[8]]));
                self.cmd_get_configuration(alloc);
            }
            // GET EVENT STATUS NOTIFICATION
            0x4A => {
                let alloc = usize::from(u16::from_be_bytes([cdb[7], cdb[8]]));
                self.cmd_get_event_status_notification(cdb[1], cdb[4], alloc);
            }
            // READ DISC INFORMATION
            0x51 => {
                let alloc = usize::from(u16::from_be_bytes([cdb[7], cdb[8]]));
                self.cmd_read_disc_information(alloc);
            }
            // MODE SENSE (10)
            0x5A => {
                let page = cdb[2] & 0x3F;
                let alloc = usize::from(u16::from_be_bytes([cdb[7], cdb[8]]));
                self.cmd_mode_sense(true, page, alloc);
            }
            // READ (12)
            0xA8 => {
                let lba = u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]);
                let blocks = u32::from_be_bytes([cdb[6], cdb[7], cdb[8], cdb[9]]);
                self.cmd_read_blocks(u64::from(lba), blocks);
            }
            // MECHANISM STATUS
            0xBD => {
                let alloc = usize::from(u16::from_be_bytes([cdb[8], cdb[9]]));
                let mut buf = vec![0u8; 8];
                buf[1] = 0x00; // Door closed, tray idle
                buf.truncate(alloc);
                self.start_data_in(buf);
            }
            // READ CD
            0xBE => self.cmd_read_cd(&cdb),
            _ => self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x20, 0x00),
        }
    }

    fn cmd_read_blocks(&mut self, lba: u64, blocks: u32) {
        let Some(total) = self.total_sectors() else {
            self.fail_check_condition(sense::NOT_READY, 0x3A, 0x00);
            return;
        };
        if blocks == 0 {
            self.finish_packet_ok();
            return;
        }
        let end = lba.saturating_add(u64::from(blocks));
        let Some(byte_len) = (blocks as usize).checked_mul(ATAPI_SECTOR_SIZE) else {
            self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x21, 0x00);
            return;
        };
        if end > total || byte_len > MAX_READ_TRANSFER_BYTES {
            self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x21, 0x00);
            return;
        }

        let offset = lba * (ATAPI_SECTOR_SIZE as u64);
        let mut buf = vec![0u8; byte_len];
        let Some(ref mut backend) = self.backend else {
            self.fail_check_condition(sense::NOT_READY, 0x3A, 0x00);
            return;
        };
        if backend.read_at(offset, &mut buf).is_err() {
            self.fail_check_condition(sense::MEDIUM_ERROR, 0x11, 0x00);
            return;
        }
        self.io_ops = self.io_ops.saturating_add(1);
        self.start_data_in(buf);
    }

    fn cmd_read_cd(&mut self, cdb: &[u8; 12]) {
        let Some(total) = self.total_sectors() else {
            self.fail_check_condition(sense::NOT_READY, 0x3A, 0x00);
            return;
        };
        let expected_type = (cdb[1] >> 2) & 0x07;
        match expected_type {
            // All types (0) or Mode 1 (2) match an ISO-9660 / HFS Mode 1 data disc.
            0 | 2 => {}
            // Audio / Mode 2 sector types do not match a Mode 1 data track.
            1 | 3 | 4 | 5 => {
                self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x64, 0x00);
                return;
            }
            _ => {
                self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x24, 0x00);
                return;
            }
        }

        let lba = u64::from(u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]));
        let blocks = (u32::from(cdb[6]) << 16) | (u32::from(cdb[7]) << 8) | u32::from(cdb[8]);
        let flags = cdb[9];
        let subch = cdb[10] & 0x07;

        let include_sync = (flags & 0x80) != 0;
        let header_code = (flags >> 5) & 0x03;
        let include_header = matches!(header_code, 1 | 3);
        let include_user = (flags & 0x10) != 0;
        let include_edc_ecc = (flags & 0x08) != 0;
        let c2_bytes = match (flags >> 1) & 0x03 {
            0 => 0usize,
            1 => 294,
            2 => 296,
            _ => {
                self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x24, 0x00);
                return;
            }
        };
        let subch_bytes = match subch {
            0 => 0usize,
            1 | 4 => 96,
            2 => 16,
            _ => {
                self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x24, 0x00);
                return;
            }
        };

        if blocks == 0 {
            self.finish_packet_ok();
            return;
        }
        let end = lba.saturating_add(u64::from(blocks));
        if end > total {
            self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x21, 0x00);
            return;
        }

        let sector_stride = (if include_sync { 12 } else { 0 })
            + (if include_header { 4 } else { 0 })
            + (if include_user { ATAPI_SECTOR_SIZE } else { 0 })
            + (if include_edc_ecc { 288 } else { 0 })
            + c2_bytes
            + subch_bytes;
        if sector_stride == 0 {
            self.finish_packet_ok();
            return;
        }

        let Some(total_bytes) = (blocks as usize).checked_mul(sector_stride) else {
            self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x21, 0x00);
            return;
        };
        if total_bytes > MAX_READ_TRANSFER_BYTES {
            self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x21, 0x00);
            return;
        }

        let user_data = if include_user {
            let byte_len = (blocks as usize) * ATAPI_SECTOR_SIZE;
            let mut raw = vec![0u8; byte_len];
            let Some(ref mut backend) = self.backend else {
                self.fail_check_condition(sense::NOT_READY, 0x3A, 0x00);
                return;
            };
            if backend
                .read_at(lba * (ATAPI_SECTOR_SIZE as u64), &mut raw)
                .is_err()
            {
                self.fail_check_condition(sense::MEDIUM_ERROR, 0x11, 0x00);
                return;
            }
            raw
        } else {
            Vec::new()
        };

        const SYNC_PATTERN: [u8; 12] = [
            0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00,
        ];
        let mut out = Vec::with_capacity(total_bytes);
        for idx in 0..(blocks as usize) {
            if include_sync {
                out.extend_from_slice(&SYNC_PATTERN);
            }
            if include_header {
                let cur_lba = lba.saturating_add(idx as u64).min(u64::from(u32::MAX)) as u32;
                let [_, m, s, f] = lba_to_msf(cur_lba);
                out.extend_from_slice(&[to_bcd(m), to_bcd(s), to_bcd(f), 0x01]);
            }
            if include_user {
                let start = idx * ATAPI_SECTOR_SIZE;
                out.extend_from_slice(&user_data[start..start + ATAPI_SECTOR_SIZE]);
            }
            let trailing_zeros = (if include_edc_ecc { 288 } else { 0 }) + c2_bytes + subch_bytes;
            if trailing_zeros > 0 {
                out.resize(out.len() + trailing_zeros, 0);
            }
        }

        self.io_ops = self.io_ops.saturating_add(1);
        self.start_data_in(out);
    }

    fn cmd_read_toc(&mut self, cdb: &[u8; 12]) {
        let Some(sectors) = self.total_sectors() else {
            self.fail_check_condition(sense::NOT_READY, 0x3A, 0x00);
            return;
        };
        let msf = (cdb[1] & 0x02) != 0;
        let mut format = cdb[2] & 0x0F;
        if format == 0 {
            format = (cdb[9] >> 6) & 0x03;
        }
        let track = cdb[6];
        let alloc = usize::from(u16::from_be_bytes([cdb[7], cdb[8]]));
        let lead_out = sectors.min(u64::from(u32::MAX)) as u32;

        let mut buf = Vec::new();
        match format {
            // Format 0: Formatted TOC (Track 1 data + Lead-Out 0xAA)
            0 => {
                if track > 1 && track != 0xAA {
                    self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x24, 0x00);
                    return;
                }
                buf.extend_from_slice(&[0x00, 0x00, 0x01, 0x01]);
                if track <= 1 {
                    buf.extend_from_slice(&[0x00, 0x14, 0x01, 0x00]);
                    push_toc_addr(&mut buf, 0, msf);
                }
                buf.extend_from_slice(&[0x00, 0x14, 0xAA, 0x00]);
                push_toc_addr(&mut buf, lead_out, msf);
            }
            // Format 1: Multi-session Information (single session starting at Track 1)
            1 => {
                buf.extend_from_slice(&[0x00, 0x00, 0x01, 0x01]);
                buf.extend_from_slice(&[0x00, 0x14, 0x01, 0x00]);
                push_toc_addr(&mut buf, 0, msf);
            }
            // Format 2: Raw Full TOC
            2 => {
                let [_, lo_m, lo_s, lo_f] = lba_to_msf(lead_out);
                buf.extend_from_slice(&[0x00, 0x00, 0x01, 0x01]);
                // Point 0xA0: First track = 1, disc type = CD-ROM (0x00)
                buf.extend_from_slice(&[1, 0x14, 0, 0xA0, 0, 0, 0, 0, 1, 0, 0]);
                // Point 0xA1: Last track = 1
                buf.extend_from_slice(&[1, 0x14, 0, 0xA1, 0, 0, 0, 0, 1, 0, 0]);
                // Point 0xA2: Lead-out position
                buf.extend_from_slice(&[1, 0x14, 0, 0xA2, 0, 0, 0, 0, lo_m, lo_s, lo_f]);
                // Point 0x01: Track 1 starts at 00:02:00
                buf.extend_from_slice(&[1, 0x14, 0, 0x01, 0, 0, 0, 0, 0, 2, 0]);
            }
            _ => {
                self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x24, 0x00);
                return;
            }
        }

        let data_len = (buf.len().saturating_sub(2)) as u16;
        buf[0..2].copy_from_slice(&data_len.to_be_bytes());
        buf.truncate(alloc);
        self.start_data_in(buf);
    }

    fn cmd_mode_sense(&mut self, ten_byte: bool, page: u8, alloc: usize) {
        let mut pages = Vec::new();
        match page {
            0x01 => push_mode_page_01(&mut pages),
            0x2A => push_mode_page_2a(&mut pages),
            0x3F => {
                push_mode_page_01(&mut pages);
                push_mode_page_2a(&mut pages);
            }
            _ => {
                self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x24, 0x00);
                return;
            }
        }

        let media_type = if self.backend.is_some() { 0x01 } else { 0x70 };
        let mut buf = Vec::new();
        if ten_byte {
            let mode_len = (6 + pages.len()) as u16;
            buf.extend_from_slice(&mode_len.to_be_bytes());
            buf.push(media_type);
            buf.extend_from_slice(&[0, 0, 0, 0, 0]);
        } else {
            let mode_len = (3 + pages.len()) as u8;
            buf.extend_from_slice(&[mode_len, media_type, 0, 0]);
        }
        buf.extend_from_slice(&pages);
        buf.truncate(alloc);
        self.start_data_in(buf);
    }

    fn cmd_get_configuration(&mut self, alloc: usize) {
        let profile: u16 = if self.backend.is_some() {
            0x0008
        } else {
            0x0000
        };
        let mut buf = Vec::with_capacity(24);
        buf.extend_from_slice(&[0, 0, 0, 0]); // Data length filled below
        buf.extend_from_slice(&[0, 0]);
        buf.extend_from_slice(&profile.to_be_bytes());
        // Feature 0x0000: Profile List (CD-ROM 0x0008)
        buf.extend_from_slice(&[0x00, 0x00, 0x03, 0x04]);
        buf.extend_from_slice(&[0x00, 0x08, u8::from(self.backend.is_some()), 0x00]);
        // Feature 0x0001: Core (ATAPI physical interface = 2)
        buf.extend_from_slice(&[0x00, 0x01, 0x03, 0x04, 0x00, 0x00, 0x00, 0x02]);
        let data_len = (buf.len().saturating_sub(4)) as u32;
        buf[0..4].copy_from_slice(&data_len.to_be_bytes());
        buf.truncate(alloc);
        self.start_data_in(buf);
    }

    fn cmd_get_event_status_notification(&mut self, flags: u8, request_mask: u8, alloc: usize) {
        if (flags & 0x01) == 0 {
            self.fail_check_condition(sense::ILLEGAL_REQUEST, 0x24, 0x00);
            return;
        }
        let media_requested = (request_mask & 0x10) != 0;
        let mut buf = Vec::with_capacity(8);
        if media_requested {
            buf.extend_from_slice(&[0x00, 0x06, 0x04, 0x10]);
            let event = self.pending_media_event;
            if alloc >= 5 {
                self.pending_media_event = media_event::NO_CHANGE;
            }
            let media_status = if self.backend.is_some() { 0x02 } else { 0x00 };
            buf.extend_from_slice(&[event, media_status, 0x00, 0x00]);
        } else {
            buf.extend_from_slice(&[0x00, 0x02, 0x80, 0x10]);
        }
        buf.truncate(alloc);
        self.start_data_in(buf);
    }

    fn cmd_read_disc_information(&mut self, alloc: usize) {
        if self.backend.is_none() {
            self.fail_check_condition(sense::NOT_READY, 0x3A, 0x00);
            return;
        }
        let mut buf = vec![0u8; 34];
        buf[0..2].copy_from_slice(&32u16.to_be_bytes());
        buf[2] = 0x0E; // Complete disc, complete last session
        buf[3] = 0x01; // First track = 1
        buf[4] = 0x01; // Number of sessions (LSB) = 1
        buf[5] = 0x01; // First track in last session = 1
        buf[6] = 0x01; // Last track in last session = 1
        buf.truncate(alloc);
        self.start_data_in(buf);
    }

    fn start_data_in(&mut self, data: Vec<u8>) {
        if data.is_empty() {
            self.finish_packet_ok();
            return;
        }
        self.data_buf = data;
        self.data_pos = 0;
        self.tf.error = 0;
        if self.dma_enabled {
            self.chunk_end = self.data_buf.len();
            self.phase = TransferPhase::Dma(TransferDir::Read);
            self.packet_phase = PacketPhase::DmaDataIn;
            self.tf.sector_count = ireason::IO;
            self.tf.status = status::DRDY | status::DSC | status::DRQ;
            self.irq_pending = false;
        } else {
            self.phase = TransferPhase::Pio(TransferDir::Read);
            self.packet_phase = PacketPhase::PioDataIn;
            self.arm_next_pio_chunk();
        }
    }

    fn arm_next_pio_chunk(&mut self) {
        let remaining = self.data_buf.len().saturating_sub(self.data_pos);
        let chunk = remaining.min(self.byte_count_limit.max(2));
        self.chunk_end = self.data_pos + chunk;
        self.tf.sector_count = ireason::IO;
        self.tf.cyl_low = (chunk & 0xFF) as u8;
        self.tf.cyl_high = ((chunk >> 8) & 0xFF) as u8;
        self.tf.status = status::DRDY | status::DSC | status::DRQ;
        self.irq_pending = true;
    }

    fn finish_packet_ok(&mut self) {
        self.clear_transfer();
        self.tf.error = 0;
        self.tf.sector_count = ireason::COD | ireason::IO;
        self.tf.status = status::DRDY | status::DSC;
        self.irq_pending = true;
    }

    fn fail_check_condition(&mut self, sense_key: u8, asc: u8, ascq: u8) {
        self.clear_transfer();
        self.sense_key = sense_key & 0x0F;
        self.asc = asc;
        self.ascq = ascq;
        self.tf.error = (self.sense_key << 4) | error::ABRT;
        self.tf.sector_count = ireason::COD | ireason::IO;
        self.tf.status = status::DRDY | status::DSC | status::ERR;
        self.irq_pending = true;
    }

    fn complete_ata_ok(&mut self) {
        self.tf.error = 0;
        self.tf.status = status::DRDY | status::DSC;
        self.irq_pending = true;
    }

    fn abort_ata_command(&mut self, preserve_signature: bool) {
        self.clear_transfer();
        if preserve_signature {
            self.tf.sector_count = 0x01;
            self.tf.sector_number = 0x01;
            self.tf.cyl_low = 0x14;
            self.tf.cyl_high = 0xEB;
        }
        self.tf.error = error::ABRT;
        self.tf.status = status::DRDY | status::DSC | status::ERR;
        self.irq_pending = true;
    }

    fn total_sectors(&self) -> Option<u64> {
        self.backend
            .as_ref()
            .map(|b| b.size_bytes() / (ATAPI_SECTOR_SIZE as u64))
    }

    fn build_identify_packet_block(&self) -> Vec<u8> {
        let mut w = [0u16; 256];
        // ATAPI (10b), CD-ROM (5), removable (bit 7), polling DRQ (00b), 12-byte packet (00b).
        w[0] = 0x8580;
        write_ata_string(&mut w, 10, 10, "RPPC-CD0001");
        write_ata_string(&mut w, 23, 4, &self.revision);
        let full_model = format!("{} {}", self.vendor, self.model);
        write_ata_string(&mut w, 27, 20, &full_model);
        // Capabilities: DMA (bit 8) | LBA (bit 9) | IORDY (bit 11).
        w[49] = 0x0B00;
        w[53] = 0x0002; // Words 64..70 valid
        let mwdma_bit = 1u16 << (8 + u16::from(self.active_mwdma.min(2)));
        w[63] = 0x0007 | mwdma_bit;
        w[64] = 0x0003; // PIO modes 3 and 4
        w[65] = 120;
        w[66] = 120;
        w[67] = 120;
        w[68] = 120;
        w[80] = 0x001E; // ATA/ATAPI-4
        w[82] = 0x0214; // PACKET, removable media, DEVICE RESET
        w[83] = 0x4000;
        w[84] = 0x4000;
        w[85] = 0x0214;
        w[86] = 0x0000;
        w[87] = 0x4000;
        finalize_identify_checksum(&mut w)
    }
}

impl Snapshotable for AtapiCdrom {
    fn snapshot_id(&self) -> &'static str {
        "storage.atapi_cdrom"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        self.tf.save_state(writer)?;
        writer.write_u8(self.active_mwdma)?;
        writer.write_u8(encode_phase(self.phase))?;
        writer.write_u8(self.packet_phase.encode())?;
        writer.write_bytes(&self.cdb_buf)?;
        writer.write_u8(self.cdb_pos as u8)?;
        writer.write_bytes(&self.data_buf)?;
        writer.write_u32(self.data_pos as u32)?;
        writer.write_u32(self.chunk_end as u32)?;
        writer.write_u32(self.byte_count_limit as u32)?;
        writer.write_bool(self.dma_enabled)?;
        writer.write_u8(self.sense_key)?;
        writer.write_u8(self.asc)?;
        writer.write_u8(self.ascq)?;
        writer.write_bool(self.unit_attention)?;
        writer.write_bool(self.prevent_removal)?;
        writer.write_bool(self.guest_ejected)?;
        writer.write_bool(self.irq_pending)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.tf.load_state(reader)?;
        self.active_mwdma = reader.read_u8()?;
        self.phase = decode_phase(reader.read_u8()?)?;
        self.packet_phase = PacketPhase::decode(reader.read_u8()?)?;
        let cdb = reader.read_bytes()?;
        if cdb.len() != 12 {
            return Err(SnapshotError::CorruptData("invalid ATAPI CDB buffer size"));
        }
        self.cdb_buf.copy_from_slice(&cdb);
        self.cdb_pos = usize::from(reader.read_u8()?).min(12);
        self.data_buf = reader.read_bytes()?;
        self.data_pos = reader.read_u32()? as usize;
        self.chunk_end = reader.read_u32()? as usize;
        self.byte_count_limit = reader.read_u32()? as usize;
        self.dma_enabled = reader.read_bool()?;
        self.sense_key = reader.read_u8()?;
        self.asc = reader.read_u8()?;
        self.ascq = reader.read_u8()?;
        self.unit_attention = reader.read_bool()?;
        self.pending_media_event = media_event::NO_CHANGE;
        self.prevent_removal = reader.read_bool()?;
        self.guest_ejected = reader.read_bool()?;
        self.irq_pending = reader.read_bool()?;
        Ok(())
    }
}

fn copy_padded_ascii(dst: &mut [u8], src: &str) {
    dst.fill(b' ');
    let bytes = src.as_bytes();
    let len = bytes.len().min(dst.len());
    dst[..len].copy_from_slice(&bytes[..len]);
}

/// Converts a logical CD-ROM sector address to `[0, minute, second, frame]` (includes 2s pregap).
const fn lba_to_msf(lba: u32) -> [u8; 4] {
    let frames_total = lba.saturating_add(150);
    let f = (frames_total % 75) as u8;
    let secs_total = frames_total / 75;
    let s = (secs_total % 60) as u8;
    let mins_raw = secs_total / 60;
    let m = if mins_raw > 99 { 99 } else { mins_raw as u8 };
    [0, m, s, f]
}

const fn to_bcd(val: u8) -> u8 {
    let clamped = if val > 99 { 99 } else { val };
    ((clamped / 10) << 4) | (clamped % 10)
}

fn push_toc_addr(buf: &mut Vec<u8>, lba: u32, msf: bool) {
    if msf {
        buf.extend_from_slice(&lba_to_msf(lba));
    } else {
        buf.extend_from_slice(&lba.to_be_bytes());
    }
}

fn push_mode_page_01(out: &mut Vec<u8>) {
    out.extend_from_slice(&[
        0x01, 0x0A, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00,
    ]);
}

fn push_mode_page_2a(out: &mut Vec<u8>) {
    out.extend_from_slice(&[
        0x2A, 0x18, // Page 0x2A, 24 additional bytes
        0x01, 0x00, // CD-R read supported
        0x71, 0x60, // Multisession, Mode 2 Form 1/2, XA
        0x29, 0x00, // Tray loading, eject + lock supported
        0x10, 0x8A, // Max read speed (~24x = 4234 KB/s)
        0x00, 0x00, // Number of volume levels
        0x00, 0x80, // Buffer size (128 KiB)
        0x10, 0x8A, // Current read speed
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    ]);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::storage::MemoryBlock;

    fn send_packet(cd: &mut AtapiCdrom, cdb: [u8; 12], dma: bool, byte_limit: u16) {
        cd.task_file_mut().features = u8::from(dma);
        cd.task_file_mut().cyl_low = (byte_limit & 0xFF) as u8;
        cd.task_file_mut().cyl_high = (byte_limit >> 8) as u8;
        cd.execute_command(0xA0);
        assert_eq!(cd.task_file().sector_count, ireason::COD);
        assert_ne!(cd.task_file().status & status::DRQ, 0);
        assert!(!cd.irq_pending());
        for &pair in cdb.as_chunks::<2>().0 {
            let word = u16::from_le_bytes(pair);
            cd.write_data(2, u32::from(word));
        }
    }

    fn drain_pio_packet(cd: &mut AtapiCdrom) -> Vec<u8> {
        let mut out = Vec::new();
        while (cd.task_file().status & status::DRQ) != 0 {
            let chunk_len =
                (usize::from(cd.task_file().cyl_high) << 8) | usize::from(cd.task_file().cyl_low);
            let words = chunk_len.div_ceil(2);
            for _ in 0..words {
                let w = cd.read_data(2) as u16;
                out.extend_from_slice(&w.to_le_bytes());
            }
            if chunk_len % 2 == 1 {
                out.pop();
            }
        }
        out
    }

    #[test]
    fn signature_identify_packet_and_pio_dma_read_roundtrip() {
        let mut raw = vec![0u8; 4 * ATAPI_SECTOR_SIZE];
        for (idx, b) in raw.iter_mut().enumerate() {
            *b = ((idx * 7) ^ (idx >> 8)) as u8;
        }
        let mut cd = AtapiCdrom::new(Some(Box::new(MemoryBlock::from_bytes(
            raw.clone(),
            ATAPI_SECTOR_SIZE as u32,
            true,
        ))));

        // Initial signature is ATAPI (0x14 / 0xEB) and IDENTIFY DEVICE aborts while keeping it.
        assert_eq!(cd.task_file().cyl_low, 0x14);
        assert_eq!(cd.task_file().cyl_high, 0xEB);
        cd.execute_command(0xEC);
        assert_ne!(cd.task_file().status & status::ERR, 0);
        assert_eq!(cd.task_file().cyl_low, 0x14);
        assert_eq!(cd.task_file().cyl_high, 0xEB);

        // IDENTIFY PACKET DEVICE returns valid checksum and CD-ROM config word.
        cd.execute_command(0xA1);
        let id = drain_pio_packet(&mut cd);
        assert_eq!(id.len(), 512);
        assert_eq!(id.iter().fold(0u8, |a, &b| a.wrapping_add(b)), 0);
        assert_eq!(u16::from_le_bytes([id[0], id[1]]), 0x8580);

        // READ CAPACITY(10) reports 4 sectors -> last_lba = 3, block_size = 2048.
        let mut cdb = [0u8; 12];
        cdb[0] = 0x25;
        send_packet(&mut cd, cdb, false, 0xFFFE);
        let cap = drain_pio_packet(&mut cd);
        assert_eq!(cap.len(), 8);
        assert_eq!(u32::from_be_bytes(cap[0..4].try_into().unwrap()), 3);
        assert_eq!(u32::from_be_bytes(cap[4..8].try_into().unwrap()), 2048);

        // READ TOC Format 0 (LBA) returns Track 1 + Lead-out 0xAA at LBA 4.
        let mut toc_cdb = [0u8; 12];
        toc_cdb[0] = 0x43;
        toc_cdb[7..9].copy_from_slice(&20u16.to_be_bytes());
        send_packet(&mut cd, toc_cdb, false, 0xFFFE);
        let toc = drain_pio_packet(&mut cd);
        assert_eq!(toc.len(), 20);
        assert_eq!(toc[6], 1);
        assert_eq!(toc[14], 0xAA);
        assert_eq!(u32::from_be_bytes(toc[16..20].try_into().unwrap()), 4);

        // Chunked PIO READ(10): 2 sectors at LBA 1 with 1024-byte PIO chunks.
        let mut read_cdb = [0u8; 12];
        read_cdb[0] = 0x28;
        read_cdb[2..6].copy_from_slice(&1u32.to_be_bytes());
        read_cdb[7..9].copy_from_slice(&2u16.to_be_bytes());
        send_packet(&mut cd, read_cdb, false, 1024);
        let pio_data = drain_pio_packet(&mut cd);
        assert_eq!(pio_data, raw[ATAPI_SECTOR_SIZE..3 * ATAPI_SECTOR_SIZE]);

        // DBDMA READ(10): 2 sectors at LBA 2 via dma_read.
        read_cdb[2..6].copy_from_slice(&2u32.to_be_bytes());
        send_packet(&mut cd, read_cdb, true, 0xFFFE);
        assert_eq!(cd.phase(), TransferPhase::Dma(TransferDir::Read));
        let mut dma_out = vec![0u8; 2 * ATAPI_SECTOR_SIZE];
        assert_eq!(
            cd.dma_read(&mut dma_out),
            Some((2 * ATAPI_SECTOR_SIZE, true))
        );
        assert!(cd.irq_pending());
        assert_eq!(dma_out, raw[2 * ATAPI_SECTOR_SIZE..4 * ATAPI_SECTOR_SIZE]);
    }

    #[test]
    fn unit_attention_prevent_lock_and_guest_software_eject() {
        let mut cd = AtapiCdrom::new(None);

        // Empty drive returns NOT READY (0x02 / 0x3A / 0x00).
        send_packet(&mut cd, [0u8; 12], false, 0xFFFE);
        assert_ne!(cd.task_file().status & status::ERR, 0);
        assert_eq!(cd.task_file().error >> 4, sense::NOT_READY);

        // Insert disc -> UNIT ATTENTION on next TUR, then REQUEST SENSE reports 0x06/0x28/0x00.
        cd.insert_media(Box::new(MemoryBlock::new(
            2 * ATAPI_SECTOR_SIZE,
            ATAPI_SECTOR_SIZE as u32,
            true,
        )));
        send_packet(&mut cd, [0u8; 12], false, 0xFFFE);
        assert_eq!(cd.task_file().error >> 4, sense::UNIT_ATTENTION);
        let mut rs = [0u8; 12];
        rs[0] = 0x03;
        rs[4] = 18;
        send_packet(&mut cd, rs, false, 0xFFFE);
        let sense_bytes = drain_pio_packet(&mut cd);
        assert_eq!(sense_bytes[2], sense::UNIT_ATTENTION);
        assert_eq!(sense_bytes[12], 0x28);

        // Lock tray -> START STOP UNIT eject must be rejected.
        let mut lock = [0u8; 12];
        lock[0] = 0x1E;
        lock[4] = 0x01;
        send_packet(&mut cd, lock, false, 0xFFFE);
        assert!(cd.is_locked());

        let mut eject = [0u8; 12];
        eject[0] = 0x1B;
        eject[4] = 0x02; // LoEj=1, Start=0
        send_packet(&mut cd, eject, false, 0xFFFE);
        assert_ne!(cd.task_file().status & status::ERR, 0);
        assert!(cd.has_media());
        assert!(!cd.take_guest_ejected());

        // Unlock tray -> START STOP UNIT eject empties drive and flags guest_ejected.
        lock[4] = 0x00;
        send_packet(&mut cd, lock, false, 0xFFFE);
        send_packet(&mut cd, eject, false, 0xFFFE);
        assert_eq!(cd.task_file().status & status::ERR, 0);
        assert!(!cd.has_media());
        assert!(cd.take_guest_ejected());
        assert!(!cd.take_guest_ejected());
    }

    #[test]
    fn identify_packet_device_drains_without_spurious_status_irq() {
        let mut cd = AtapiCdrom::new(None);
        cd.execute_command(0xA1);
        assert!(cd.irq_pending());
        assert_ne!(cd.task_file().status & status::DRQ, 0);
        cd.clear_irq();
        assert!(!cd.irq_pending());

        let id = drain_pio_packet(&mut cd);
        assert_eq!(id.len(), 512);
        assert_eq!(cd.task_file().status, status::DRDY | status::DSC);
        assert!(!cd.irq_pending());
    }

    #[test]
    fn read_cd_mode1_raw_and_user_data() {
        let mut raw = vec![0u8; 3 * ATAPI_SECTOR_SIZE];
        for (idx, b) in raw.iter_mut().enumerate() {
            *b = ((idx * 13) ^ 0x5A) as u8;
        }
        let mut cd = AtapiCdrom::new(Some(Box::new(MemoryBlock::from_bytes(
            raw.clone(),
            ATAPI_SECTOR_SIZE as u32,
            true,
        ))));

        // READ CD (0xBE) with flags 0xF8 (Sync + Header + User Data + EDC/ECC) = 2352B/sector.
        let mut cdb = [0u8; 12];
        cdb[0] = 0xBE;
        cdb[1] = 2 << 2; // Expected Sector Type = Mode 1
        cdb[2..6].copy_from_slice(&1u32.to_be_bytes());
        cdb[8] = 2; // 2 blocks
        cdb[9] = 0xF8;
        send_packet(&mut cd, cdb, false, 0xFFFE);
        let data = drain_pio_packet(&mut cd);
        assert_eq!(data.len(), 2 * 2352);
        // Sync bytes
        assert_eq!(
            &data[0..12],
            &[
                0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00
            ]
        );
        // LBA 1 + 150 pregap = 151 frames = 00:02:01 in BCD + Mode 1 (0x01)
        assert_eq!(&data[12..16], &[0x00, 0x02, 0x01, 0x01]);
        assert_eq!(
            &data[16..16 + ATAPI_SECTOR_SIZE],
            &raw[ATAPI_SECTOR_SIZE..2 * ATAPI_SECTOR_SIZE]
        );
        assert!(data[16 + ATAPI_SECTOR_SIZE..2352].iter().all(|&b| b == 0));
        // Second sector: LBA 2 -> 00:02:02 in BCD + Mode 1
        assert_eq!(&data[2352 + 12..2352 + 16], &[0x00, 0x02, 0x02, 0x01]);
        assert_eq!(
            &data[2352 + 16..2352 + 16 + ATAPI_SECTOR_SIZE],
            &raw[2 * ATAPI_SECTOR_SIZE..3 * ATAPI_SECTOR_SIZE]
        );

        // User-data-only READ CD (flags = 0x10) returns 2048 bytes/sector.
        cdb[1] = 0; // Expected Sector Type = All
        cdb[2..6].copy_from_slice(&0u32.to_be_bytes());
        cdb[8] = 1;
        cdb[9] = 0x10;
        send_packet(&mut cd, cdb, false, 0xFFFE);
        let user_only = drain_pio_packet(&mut cd);
        assert_eq!(user_only, raw[..ATAPI_SECTOR_SIZE]);

        // CD-DA expected sector type on Mode 1 disc fails with ILLEGAL MODE FOR THIS TRACK (0x64).
        cdb[1] = 1 << 2;
        send_packet(&mut cd, cdb, false, 0xFFFE);
        assert_ne!(cd.task_file().status & status::ERR, 0);
        assert_eq!(cd.task_file().error >> 4, sense::ILLEGAL_REQUEST);
        let mut rs = [0u8; 12];
        rs[0] = 0x03;
        rs[4] = 18;
        send_packet(&mut cd, rs, false, 0xFFFE);
        let sense_bytes = drain_pio_packet(&mut cd);
        assert_eq!(sense_bytes[12], 0x64);
    }

    #[test]
    fn get_event_status_notification_tracks_media_lifecycle() {
        let mut cd = AtapiCdrom::new(None);
        let mut gesn = [0u8; 12];
        gesn[0] = 0x4A;
        gesn[1] = 0x01; // Polled (IMMD = 1)
        gesn[4] = 0x10; // Media class
        gesn[8] = 8;

        // Empty tray, no event.
        send_packet(&mut cd, gesn, false, 0xFFFE);
        let resp = drain_pio_packet(&mut cd);
        assert_eq!(resp, vec![0x00, 0x06, 0x04, 0x10, 0x00, 0x00, 0x00, 0x00]);

        // Insert disc -> NewMedia (0x02), MediaPresent (0x02); second poll clears to NoChange.
        cd.insert_media(Box::new(MemoryBlock::new(
            ATAPI_SECTOR_SIZE,
            ATAPI_SECTOR_SIZE as u32,
            true,
        )));
        send_packet(&mut cd, gesn, false, 0xFFFE);
        assert_eq!(
            drain_pio_packet(&mut cd),
            vec![0x00, 0x06, 0x04, 0x10, 0x02, 0x02, 0x00, 0x00]
        );
        send_packet(&mut cd, gesn, false, 0xFFFE);
        assert_eq!(
            drain_pio_packet(&mut cd),
            vec![0x00, 0x06, 0x04, 0x10, 0x00, 0x02, 0x00, 0x00]
        );

        // Replace disc directly -> MediaChanged (0x04).
        cd.insert_media(Box::new(MemoryBlock::new(
            2 * ATAPI_SECTOR_SIZE,
            ATAPI_SECTOR_SIZE as u32,
            true,
        )));
        send_packet(&mut cd, gesn, false, 0xFFFE);
        assert_eq!(
            drain_pio_packet(&mut cd),
            vec![0x00, 0x06, 0x04, 0x10, 0x04, 0x02, 0x00, 0x00]
        );

        // Host eject -> MediaRemoval (0x03), MediaPresent cleared.
        cd.eject_media();
        send_packet(&mut cd, gesn, false, 0xFFFE);
        assert_eq!(
            drain_pio_packet(&mut cd),
            vec![0x00, 0x06, 0x04, 0x10, 0x03, 0x00, 0x00, 0x00]
        );
    }
}
