//! Reusable SCSI-2 bus and target device models (`ScsiBus`, `ScsiDisk`, `ScsiCdrom`).
//!
//! Controller-agnostic parallel SCSI-2 state machine and SBC/MMC command handlers shared by
//! Apple `MESH` (`heathrow`) and future PCI SCSI HBAs.
//!
//! # Unimplemented Hardware Scope
//!
//! - Tagged command queuing (`SIMPLE`/`HEAD`/`ORDERED QUEUE TAG`), disconnect/reselect,
//!   wide (16-bit) SCSI negotiation (`WDTR`), and CD-DA audio playback are not modeled.

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::storage::{BlockBackend, BlockError};

/// Standard SCSI hard disk logical sector size in bytes.
pub const SCSI_DISK_SECTOR_SIZE: usize = 512;

/// Default SCSI CD-ROM logical sector size in bytes (also switchable to `512` via `MODE SELECT`).
pub const SCSI_CDROM_DEFAULT_SECTOR_SIZE: usize = 2048;

/// Maximum SCSI targets on an 8-bit narrow SCSI bus (Target IDs `0..=6`; Initiator is ID `7`).
pub const SCSI_MAX_TARGETS: usize = 7;

/// Upper safety bound on a single SCSI data transfer buffer (64 MiB).
const MAX_TRANSFER_BYTES: usize = 64 * 1024 * 1024;

/// SCSI-2 bus information transfer phases (`BS0[2:0] = MSG | CD | IO`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScsiPhase {
    BusFree,
    DataOut,
    DataIn,
    Command,
    Status,
    MsgOut,
    MsgIn,
}

impl ScsiPhase {
    /// Returns the 3-bit SCSI bus phase signals `(MSG << 2) | (CD << 1) | IO`.
    pub const fn bus_bits(self) -> u8 {
        match self {
            Self::BusFree => 0x00,
            Self::DataOut => 0x00,
            Self::DataIn => 0x01,
            Self::Command => 0x02,
            Self::Status => 0x03,
            Self::MsgOut => 0x06,
            Self::MsgIn => 0x07,
        }
    }

    const fn encode(self) -> u8 {
        match self {
            Self::BusFree => 0,
            Self::DataOut => 1,
            Self::DataIn => 2,
            Self::Command => 3,
            Self::Status => 4,
            Self::MsgOut => 5,
            Self::MsgIn => 6,
        }
    }

    fn decode(tag: u8) -> SnapshotResult<Self> {
        match tag {
            0 => Ok(Self::BusFree),
            1 => Ok(Self::DataOut),
            2 => Ok(Self::DataIn),
            3 => Ok(Self::Command),
            4 => Ok(Self::Status),
            5 => Ok(Self::MsgOut),
            6 => Ok(Self::MsgIn),
            _ => Err(SnapshotError::CorruptData("invalid SCSI phase tag")),
        }
    }
}

/// SCSI-2 status byte codes (`SAM-2`).
pub mod status {
    pub const GOOD: u8 = 0x00;
    pub const CHECK_CONDITION: u8 = 0x02;
}

/// SCSI-2 sense key constants.
mod sense {
    pub const NO_SENSE: u8 = 0x00;
    pub const NOT_READY: u8 = 0x02;
    pub const MEDIUM_ERROR: u8 = 0x03;
    pub const ILLEGAL_REQUEST: u8 = 0x05;
    pub const UNIT_ATTENTION: u8 = 0x06;
    pub const DATA_PROTECT: u8 = 0x07;
}

/// Standard SCSI-2 message bytes.
mod msg {
    pub const COMMAND_COMPLETE: u8 = 0x00;
    pub const EXTENDED_MSG: u8 = 0x01;
    pub const ABORT: u8 = 0x06;
    pub const MESSAGE_REJECT: u8 = 0x07;
    pub const NOP: u8 = 0x08;
    pub const BUS_DEVICE_RESET: u8 = 0x0C;
    pub const EXT_SDTR: u8 = 0x01;
}

/// Apple vendor-specific Mode Page `0x30` payload recognized by Classic Mac OS Drive Setup and
/// Apple CD-ROM drivers (`"APPLE COMPUTER, INC   "`, 22 bytes).
const APPLE_MODE_PAGE_30: &[u8; 22] = b"APPLE COMPUTER, INC   ";

/// Fixed-format SCSI sense state stored per target.
#[derive(Debug, Clone, Copy, Default)]
struct SenseState {
    key: u8,
    asc: u8,
    ascq: u8,
}

impl SenseState {
    fn set(&mut self, key: u8, asc: u8, ascq: u8) {
        self.key = key;
        self.asc = asc;
        self.ascq = ascq;
    }

    fn clear(&mut self) {
        self.key = sense::NO_SENSE;
        self.asc = 0;
        self.ascq = 0;
    }

    fn build_18(&self) -> [u8; 18] {
        let mut buf = [0u8; 18];
        buf[0] = 0x70; // Current error, fixed format.
        buf[2] = self.key & 0x0F;
        buf[7] = 10; // Additional sense length.
        buf[12] = self.asc;
        buf[13] = self.ascq;
        buf
    }
}

/// Pending write/mode-select payload waiting for Data-Out completion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PendingDataOut {
    None,
    DiskWrite { lba: u64, block_count: u32 },
    ModeSelect,
}

impl PendingDataOut {
    fn write_snapshot(&self, w: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        match *self {
            Self::None => w.write_u8(0),
            Self::DiskWrite { lba, block_count } => {
                w.write_u8(1)?;
                w.write_u64(lba)?;
                w.write_u32(block_count)
            }
            Self::ModeSelect => w.write_u8(2),
        }
    }

    fn read_snapshot(r: &mut dyn SnapshotReader) -> SnapshotResult<Self> {
        match r.read_u8()? {
            0 => Ok(Self::None),
            1 => Ok(Self::DiskWrite {
                lba: r.read_u64()?,
                block_count: r.read_u32()?,
            }),
            2 => Ok(Self::ModeSelect),
            _ => Err(SnapshotError::CorruptData("invalid SCSI data-out op tag")),
        }
    }
}

/// Outcome of executing a SCSI CDB on a target.
enum CommandOutcome {
    Status(u8),
    DataIn(Vec<u8>),
    DataOut { expected: usize, op: PendingDataOut },
}

/// SCSI-2 direct-access hard disk backed by a [`BlockBackend`].
pub struct ScsiDisk {
    backend: Box<dyn BlockBackend>,
    vendor: String,
    product: String,
    revision: String,
    sense: SenseState,
    io_ops: u64,
}

impl ScsiDisk {
    /// Creates a SCSI-2 direct-access disk backed by `backend` (512-byte sectors).
    ///
    /// Uses an Apple-OEM `QUANTUM` `INQUIRY` identity alongside Mode Page `0x30` so Classic Mac OS
    /// Drive Setup recognizes the drive as supported for initialization and partitioning.
    pub fn new(backend: Box<dyn BlockBackend>) -> Self {
        Self {
            backend,
            vendor: "QUANTUM ".to_owned(),
            product: "FIREBALL_TM2110S".to_owned(),
            revision: "300X".to_owned(),
            sense: SenseState::default(),
            io_ops: 0,
        }
    }

    pub fn io_ops(&self) -> u64 {
        self.io_ops
    }

    pub fn flush(&mut self) {
        let _ = self.backend.flush();
    }

    fn total_sectors(&self) -> u64 {
        self.backend.size_bytes() / (SCSI_DISK_SECTOR_SIZE as u64)
    }

    fn execute_cdb(&mut self, cdb: &[u8], lun: u8) -> CommandOutcome {
        let op = cdb[0];
        if lun != 0 {
            return match op {
                0x12 => {
                    let alloc = usize::from(cdb.get(4).copied().unwrap_or(0));
                    let mut resp = vec![0u8; 36];
                    resp[0] = 0x7F; // Peripheral Qualifier 011b: LUN not supported.
                    resp.truncate(alloc);
                    CommandOutcome::DataIn(resp)
                }
                0x03 => {
                    let alloc = usize::from(cdb.get(4).copied().unwrap_or(0));
                    let mut s = SenseState::default();
                    s.set(sense::ILLEGAL_REQUEST, 0x25, 0x00);
                    let mut resp = s.build_18().to_vec();
                    resp.truncate(alloc);
                    CommandOutcome::DataIn(resp)
                }
                _ => {
                    self.sense.set(sense::ILLEGAL_REQUEST, 0x25, 0x00);
                    CommandOutcome::Status(status::CHECK_CONDITION)
                }
            };
        }

        match op {
            // TEST UNIT READY / REZERO UNIT / SEEK(6) / SEEK(10) / START STOP UNIT / PREVENT ALLOW
            0x00 | 0x01 | 0x0B | 0x1B | 0x1E | 0x2B => {
                self.sense.clear();
                CommandOutcome::Status(status::GOOD)
            }
            // REQUEST SENSE
            0x03 => {
                let alloc = usize::from(cdb.get(4).copied().unwrap_or(0));
                let mut resp = self.sense.build_18().to_vec();
                self.sense.clear();
                resp.truncate(alloc);
                CommandOutcome::DataIn(resp)
            }
            // FORMAT UNIT
            0x04 => {
                if self.backend.is_read_only() {
                    self.sense.set(sense::DATA_PROTECT, 0x27, 0x00);
                    CommandOutcome::Status(status::CHECK_CONDITION)
                } else {
                    self.sense.clear();
                    CommandOutcome::Status(status::GOOD)
                }
            }
            // INQUIRY
            0x12 => {
                let evpd = (cdb.get(1).copied().unwrap_or(0) & 0x01) != 0;
                let page = cdb.get(2).copied().unwrap_or(0);
                let alloc = usize::from(cdb.get(4).copied().unwrap_or(0));
                if evpd {
                    match page {
                        0x00 => {
                            let mut resp = vec![0x00, 0x00, 0x00, 0x02, 0x00, 0x80];
                            resp.truncate(alloc);
                            self.sense.clear();
                            CommandOutcome::DataIn(resp)
                        }
                        0x80 => {
                            let mut resp = vec![0x00, 0x80, 0x00, 0x08];
                            resp.extend_from_slice(b"RPPC0001");
                            resp.truncate(alloc);
                            self.sense.clear();
                            CommandOutcome::DataIn(resp)
                        }
                        _ => {
                            self.sense.set(sense::ILLEGAL_REQUEST, 0x24, 0x00);
                            CommandOutcome::Status(status::CHECK_CONDITION)
                        }
                    }
                } else {
                    let mut resp =
                        build_inquiry(0x00, false, &self.vendor, &self.product, &self.revision);
                    resp.truncate(alloc);
                    self.sense.clear();
                    CommandOutcome::DataIn(resp)
                }
            }
            // MODE SELECT(6)
            0x15 => {
                let len = usize::from(cdb.get(4).copied().unwrap_or(0));
                if len == 0 {
                    self.sense.clear();
                    CommandOutcome::Status(status::GOOD)
                } else {
                    CommandOutcome::DataOut {
                        expected: len,
                        op: PendingDataOut::ModeSelect,
                    }
                }
            }
            // MODE SELECT(10)
            0x55 => {
                let len = usize::from(u16::from_be_bytes([
                    cdb.get(7).copied().unwrap_or(0),
                    cdb.get(8).copied().unwrap_or(0),
                ]));
                if len == 0 {
                    self.sense.clear();
                    CommandOutcome::Status(status::GOOD)
                } else {
                    CommandOutcome::DataOut {
                        expected: len,
                        op: PendingDataOut::ModeSelect,
                    }
                }
            }
            // MODE SENSE(6)
            0x1A => {
                let dbd = (cdb.get(1).copied().unwrap_or(0) & 0x08) != 0;
                let page_code = cdb.get(2).copied().unwrap_or(0) & 0x3F;
                let alloc = usize::from(cdb.get(4).copied().unwrap_or(0));
                self.mode_sense(false, dbd, page_code, alloc)
            }
            // MODE SENSE(10)
            0x5A => {
                let dbd = (cdb.get(1).copied().unwrap_or(0) & 0x08) != 0;
                let page_code = cdb.get(2).copied().unwrap_or(0) & 0x3F;
                let alloc = usize::from(u16::from_be_bytes([
                    cdb.get(7).copied().unwrap_or(0),
                    cdb.get(8).copied().unwrap_or(0),
                ]));
                self.mode_sense(true, dbd, page_code, alloc)
            }
            // READ CAPACITY(10)
            0x25 => {
                let total = self.total_sectors();
                let last_lba = total.saturating_sub(1).min(u64::from(u32::MAX)) as u32;
                let mut resp = Vec::with_capacity(8);
                resp.extend_from_slice(&last_lba.to_be_bytes());
                resp.extend_from_slice(&(SCSI_DISK_SECTOR_SIZE as u32).to_be_bytes());
                self.sense.clear();
                CommandOutcome::DataIn(resp)
            }
            // READ(6)
            0x08 => {
                let lba =
                    (u64::from(cdb[1] & 0x1F) << 16) | (u64::from(cdb[2]) << 8) | u64::from(cdb[3]);
                let count = if cdb[4] == 0 {
                    256u32
                } else {
                    u32::from(cdb[4])
                };
                self.read_blocks(lba, count)
            }
            // WRITE(6)
            0x0A => {
                let lba =
                    (u64::from(cdb[1] & 0x1F) << 16) | (u64::from(cdb[2]) << 8) | u64::from(cdb[3]);
                let count = if cdb[4] == 0 {
                    256u32
                } else {
                    u32::from(cdb[4])
                };
                self.prepare_write_blocks(lba, count)
            }
            // READ(10)
            0x28 => {
                let lba = u64::from(u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]));
                let count = u32::from(u16::from_be_bytes([cdb[7], cdb[8]]));
                self.read_blocks(lba, count)
            }
            // WRITE(10)
            0x2A => {
                let lba = u64::from(u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]));
                let count = u32::from(u16::from_be_bytes([cdb[7], cdb[8]]));
                self.prepare_write_blocks(lba, count)
            }
            // READ(12)
            0xA8 => {
                let lba = u64::from(u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]));
                let count = u32::from_be_bytes([cdb[6], cdb[7], cdb[8], cdb[9]]);
                self.read_blocks(lba, count)
            }
            // WRITE(12)
            0xAA => {
                let lba = u64::from(u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]));
                let count = u32::from_be_bytes([cdb[6], cdb[7], cdb[8], cdb[9]]);
                self.prepare_write_blocks(lba, count)
            }
            // VERIFY(10)
            0x2F => {
                let lba = u64::from(u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]));
                let count = u64::from(u16::from_be_bytes([cdb[7], cdb[8]]));
                if lba.saturating_add(count) > self.total_sectors() {
                    self.sense.set(sense::ILLEGAL_REQUEST, 0x21, 0x00);
                    CommandOutcome::Status(status::CHECK_CONDITION)
                } else {
                    self.sense.clear();
                    CommandOutcome::Status(status::GOOD)
                }
            }
            // SYNCHRONIZE CACHE(10)
            0x35 => {
                let _ = self.backend.flush();
                self.sense.clear();
                CommandOutcome::Status(status::GOOD)
            }
            _ => {
                self.sense.set(sense::ILLEGAL_REQUEST, 0x20, 0x00);
                CommandOutcome::Status(status::CHECK_CONDITION)
            }
        }
    }

    fn read_blocks(&mut self, lba: u64, count: u32) -> CommandOutcome {
        if count == 0 {
            self.sense.clear();
            return CommandOutcome::Status(status::GOOD);
        }
        let total = self.total_sectors();
        if lba.saturating_add(u64::from(count)) > total {
            self.sense.set(sense::ILLEGAL_REQUEST, 0x21, 0x00);
            return CommandOutcome::Status(status::CHECK_CONDITION);
        }
        let byte_len = (count as usize).saturating_mul(SCSI_DISK_SECTOR_SIZE);
        if byte_len > MAX_TRANSFER_BYTES {
            self.sense.set(sense::ILLEGAL_REQUEST, 0x24, 0x00);
            return CommandOutcome::Status(status::CHECK_CONDITION);
        }
        let mut buf = vec![0u8; byte_len];
        let offset = lba.saturating_mul(SCSI_DISK_SECTOR_SIZE as u64);
        match self.backend.read_at(offset, &mut buf) {
            Ok(()) => {
                self.io_ops = self.io_ops.wrapping_add(1);
                self.sense.clear();
                CommandOutcome::DataIn(buf)
            }
            Err(_) => {
                self.sense.set(sense::MEDIUM_ERROR, 0x11, 0x00);
                CommandOutcome::Status(status::CHECK_CONDITION)
            }
        }
    }

    fn prepare_write_blocks(&mut self, lba: u64, count: u32) -> CommandOutcome {
        if self.backend.is_read_only() {
            self.sense.set(sense::DATA_PROTECT, 0x27, 0x00);
            return CommandOutcome::Status(status::CHECK_CONDITION);
        }
        if count == 0 {
            self.sense.clear();
            return CommandOutcome::Status(status::GOOD);
        }
        if lba.saturating_add(u64::from(count)) > self.total_sectors() {
            self.sense.set(sense::ILLEGAL_REQUEST, 0x21, 0x00);
            return CommandOutcome::Status(status::CHECK_CONDITION);
        }
        let expected = (count as usize).saturating_mul(SCSI_DISK_SECTOR_SIZE);
        if expected > MAX_TRANSFER_BYTES {
            self.sense.set(sense::ILLEGAL_REQUEST, 0x24, 0x00);
            return CommandOutcome::Status(status::CHECK_CONDITION);
        }
        CommandOutcome::DataOut {
            expected,
            op: PendingDataOut::DiskWrite {
                lba,
                block_count: count,
            },
        }
    }

    fn finish_data_out(&mut self, op: PendingDataOut, data: &[u8]) -> u8 {
        match op {
            PendingDataOut::DiskWrite { lba, .. } => {
                let offset = lba.saturating_mul(SCSI_DISK_SECTOR_SIZE as u64);
                match self.backend.write_at(offset, data) {
                    Ok(()) => {
                        self.io_ops = self.io_ops.wrapping_add(1);
                        self.sense.clear();
                        status::GOOD
                    }
                    Err(BlockError::ReadOnly) => {
                        self.sense.set(sense::DATA_PROTECT, 0x27, 0x00);
                        status::CHECK_CONDITION
                    }
                    Err(_) => {
                        self.sense.set(sense::MEDIUM_ERROR, 0x0C, 0x00);
                        status::CHECK_CONDITION
                    }
                }
            }
            PendingDataOut::ModeSelect | PendingDataOut::None => {
                self.sense.clear();
                status::GOOD
            }
        }
    }

    fn mode_sense(
        &mut self,
        ten_byte: bool,
        dbd: bool,
        page_code: u8,
        alloc: usize,
    ) -> CommandOutcome {
        let mut pages = Vec::new();
        let total_sectors = self.total_sectors();
        let sectors_per_track = 63u16;
        let heads = 16u8;
        let cylinders = (total_sectors / (u64::from(heads) * u64::from(sectors_per_track)))
            .clamp(1, 0x00FF_FFFF) as u32;

        let mut push_page = |code: u8| -> bool {
            match code {
                // Page 0x01: Read-Write Error Recovery
                0x01 => {
                    pages.extend_from_slice(&[
                        0x01, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                    ]);
                    true
                }
                // Page 0x03: Format Device
                0x03 => {
                    let mut p = [0u8; 24];
                    p[0] = 0x03;
                    p[1] = 0x16;
                    p[10..12].copy_from_slice(&sectors_per_track.to_be_bytes());
                    p[12..14].copy_from_slice(&(SCSI_DISK_SECTOR_SIZE as u16).to_be_bytes());
                    p[14..16].copy_from_slice(&1u16.to_be_bytes());
                    p[20] = 0x40; // HSEC
                    pages.extend_from_slice(&p);
                    true
                }
                // Page 0x04: Rigid Disk Geometry
                0x04 => {
                    let mut p = [0u8; 24];
                    p[0] = 0x04;
                    p[1] = 0x16;
                    p[2] = ((cylinders >> 16) & 0xFF) as u8;
                    p[3] = ((cylinders >> 8) & 0xFF) as u8;
                    p[4] = (cylinders & 0xFF) as u8;
                    p[5] = heads;
                    p[20..22].copy_from_slice(&7200u16.to_be_bytes()); // RPM
                    pages.extend_from_slice(&p);
                    true
                }
                // Page 0x30: Apple Computer copyright page (Drive Setup compatibility)
                0x30 => {
                    pages.push(0x30);
                    pages.push(APPLE_MODE_PAGE_30.len() as u8);
                    pages.extend_from_slice(APPLE_MODE_PAGE_30);
                    true
                }
                _ => false,
            }
        };

        match page_code {
            0x00 => {}
            0x3F => {
                for code in [0x01, 0x03, 0x04, 0x30] {
                    push_page(code);
                }
            }
            code => {
                if !push_page(code) {
                    self.sense.set(sense::ILLEGAL_REQUEST, 0x24, 0x00);
                    return CommandOutcome::Status(status::CHECK_CONDITION);
                }
            }
        }

        let bd_len = if dbd { 0u8 } else { 8u8 };
        let wp_flag = if self.backend.is_read_only() {
            0x80
        } else {
            0x00
        };
        let mut resp = Vec::new();
        if ten_byte {
            let total_len = (6 + usize::from(bd_len) + pages.len()) as u16;
            resp.extend_from_slice(&total_len.to_be_bytes());
            resp.push(0x00); // Medium type
            resp.push(wp_flag);
            resp.push(0x00);
            resp.push(0x00);
            resp.extend_from_slice(&u16::from(bd_len).to_be_bytes());
        } else {
            let total_len = (3 + usize::from(bd_len) + pages.len()).min(255) as u8;
            resp.push(total_len);
            resp.push(0x00);
            resp.push(wp_flag);
            resp.push(bd_len);
        }
        if !dbd {
            let blocks_24 = total_sectors.min(0x00FF_FFFF) as u32;
            resp.push(0x00); // Density code
            resp.push(((blocks_24 >> 16) & 0xFF) as u8);
            resp.push(((blocks_24 >> 8) & 0xFF) as u8);
            resp.push((blocks_24 & 0xFF) as u8);
            resp.push(0x00);
            resp.push(((SCSI_DISK_SECTOR_SIZE >> 16) & 0xFF) as u8);
            resp.push(((SCSI_DISK_SECTOR_SIZE >> 8) & 0xFF) as u8);
            resp.push((SCSI_DISK_SECTOR_SIZE & 0xFF) as u8);
        }
        resp.extend_from_slice(&pages);
        resp.truncate(alloc);
        self.sense.clear();
        CommandOutcome::DataIn(resp)
    }
}

/// SCSI-2 CD-ROM drive backed by an optional removable [`BlockBackend`].
///
/// Supports both `2048`-byte standard sectors and `512`-byte logical sectors selected via
/// `MODE SELECT` (used by Apple Open Firmware and Classic Mac OS bootable CD-ROM drivers).
pub struct ScsiCdrom {
    backend: Option<Box<dyn BlockBackend>>,
    vendor: String,
    product: String,
    revision: String,
    block_size: usize,
    sense: SenseState,
    unit_attention: bool,
    prevent_removal: bool,
    guest_ejected: bool,
    io_ops: u64,
}

impl ScsiCdrom {
    /// Creates a SCSI-2 CD-ROM drive with an optional initially inserted disc image.
    pub fn new(backend: Option<Box<dyn BlockBackend>>) -> Self {
        Self {
            backend,
            vendor: "MATSHITA".to_owned(),
            product: "CD-ROM CR-8008  ".to_owned(),
            revision: "1.0 ".to_owned(),
            block_size: SCSI_CDROM_DEFAULT_SECTOR_SIZE,
            sense: SenseState::default(),
            unit_attention: false,
            prevent_removal: false,
            guest_ejected: false,
            io_ops: 0,
        }
    }

    /// Inserts or replaces the optical medium, raising `UNIT ATTENTION` for the next guest command.
    pub fn insert_media(&mut self, backend: Box<dyn BlockBackend>) {
        self.backend = Some(backend);
        self.unit_attention = true;
        self.guest_ejected = false;
    }

    /// Ejects any inserted optical medium from the host side (bypasses guest tray lock).
    pub fn eject_media(&mut self) {
        if self.backend.take().is_some() {
            self.unit_attention = true;
        }
        self.prevent_removal = false;
    }

    pub fn has_media(&self) -> bool {
        self.backend.is_some()
    }

    pub fn io_ops(&self) -> u64 {
        self.io_ops
    }

    /// Returns `true` once if the guest requested software eject via `START STOP UNIT`.
    pub fn take_guest_ejected(&mut self) -> bool {
        std::mem::take(&mut self.guest_ejected)
    }

    fn total_blocks(&self) -> u64 {
        self.backend
            .as_ref()
            .map_or(0, |b| b.size_bytes() / (self.block_size as u64))
    }

    fn total_cd_sectors_2048(&self) -> u64 {
        self.backend.as_ref().map_or(0, |b| {
            b.size_bytes() / (SCSI_CDROM_DEFAULT_SECTOR_SIZE as u64)
        })
    }

    fn execute_cdb(&mut self, cdb: &[u8], lun: u8) -> CommandOutcome {
        let op = cdb[0];
        if lun != 0 {
            return match op {
                0x12 => {
                    let alloc = usize::from(cdb.get(4).copied().unwrap_or(0));
                    let mut resp = vec![0u8; 36];
                    resp[0] = 0x7F;
                    resp.truncate(alloc);
                    CommandOutcome::DataIn(resp)
                }
                0x03 => {
                    let alloc = usize::from(cdb.get(4).copied().unwrap_or(0));
                    let mut s = SenseState::default();
                    s.set(sense::ILLEGAL_REQUEST, 0x25, 0x00);
                    let mut resp = s.build_18().to_vec();
                    resp.truncate(alloc);
                    CommandOutcome::DataIn(resp)
                }
                _ => {
                    self.sense.set(sense::ILLEGAL_REQUEST, 0x25, 0x00);
                    CommandOutcome::Status(status::CHECK_CONDITION)
                }
            };
        }

        // INQUIRY and REQUEST SENSE never report Unit Attention.
        if !matches!(op, 0x03 | 0x12) && self.unit_attention {
            self.unit_attention = false;
            self.sense.set(sense::UNIT_ATTENTION, 0x28, 0x00);
            return CommandOutcome::Status(status::CHECK_CONDITION);
        }

        match op {
            // TEST UNIT READY
            0x00 => {
                if self.backend.is_some() {
                    self.sense.clear();
                    CommandOutcome::Status(status::GOOD)
                } else {
                    self.sense.set(sense::NOT_READY, 0x3A, 0x00);
                    CommandOutcome::Status(status::CHECK_CONDITION)
                }
            }
            // REQUEST SENSE
            0x03 => {
                let alloc = usize::from(cdb.get(4).copied().unwrap_or(0));
                let mut resp = self.sense.build_18().to_vec();
                self.sense.clear();
                resp.truncate(alloc);
                CommandOutcome::DataIn(resp)
            }
            // INQUIRY
            0x12 => {
                let alloc = usize::from(cdb.get(4).copied().unwrap_or(0));
                let mut resp =
                    build_inquiry(0x05, true, &self.vendor, &self.product, &self.revision);
                resp.truncate(alloc);
                self.sense.clear();
                CommandOutcome::DataIn(resp)
            }
            // MODE SELECT(6)
            0x15 => {
                let len = usize::from(cdb.get(4).copied().unwrap_or(0));
                if len == 0 {
                    self.sense.clear();
                    CommandOutcome::Status(status::GOOD)
                } else {
                    CommandOutcome::DataOut {
                        expected: len,
                        op: PendingDataOut::ModeSelect,
                    }
                }
            }
            // MODE SELECT(10)
            0x55 => {
                let len = usize::from(u16::from_be_bytes([
                    cdb.get(7).copied().unwrap_or(0),
                    cdb.get(8).copied().unwrap_or(0),
                ]));
                if len == 0 {
                    self.sense.clear();
                    CommandOutcome::Status(status::GOOD)
                } else {
                    CommandOutcome::DataOut {
                        expected: len,
                        op: PendingDataOut::ModeSelect,
                    }
                }
            }
            // MODE SENSE(6)
            0x1A => {
                let dbd = (cdb.get(1).copied().unwrap_or(0) & 0x08) != 0;
                let page_code = cdb.get(2).copied().unwrap_or(0) & 0x3F;
                let alloc = usize::from(cdb.get(4).copied().unwrap_or(0));
                self.mode_sense(false, dbd, page_code, alloc)
            }
            // MODE SENSE(10)
            0x5A => {
                let dbd = (cdb.get(1).copied().unwrap_or(0) & 0x08) != 0;
                let page_code = cdb.get(2).copied().unwrap_or(0) & 0x3F;
                let alloc = usize::from(u16::from_be_bytes([
                    cdb.get(7).copied().unwrap_or(0),
                    cdb.get(8).copied().unwrap_or(0),
                ]));
                self.mode_sense(true, dbd, page_code, alloc)
            }
            // START STOP UNIT
            0x1B => {
                let loej = (cdb.get(4).copied().unwrap_or(0) & 0x02) != 0;
                let start = (cdb.get(4).copied().unwrap_or(0) & 0x01) != 0;
                if loej && !start {
                    if self.prevent_removal {
                        self.sense.set(sense::ILLEGAL_REQUEST, 0x53, 0x02);
                        return CommandOutcome::Status(status::CHECK_CONDITION);
                    }
                    if self.backend.take().is_some() {
                        self.guest_ejected = true;
                        self.unit_attention = false;
                    }
                }
                self.sense.clear();
                CommandOutcome::Status(status::GOOD)
            }
            // PREVENT ALLOW MEDIUM REMOVAL
            0x1E => {
                self.prevent_removal = (cdb.get(4).copied().unwrap_or(0) & 0x01) != 0;
                self.sense.clear();
                CommandOutcome::Status(status::GOOD)
            }
            // READ CAPACITY(10)
            0x25 => {
                if self.backend.is_none() {
                    self.sense.set(sense::NOT_READY, 0x3A, 0x00);
                    return CommandOutcome::Status(status::CHECK_CONDITION);
                }
                let last_lba = self
                    .total_blocks()
                    .saturating_sub(1)
                    .min(u64::from(u32::MAX)) as u32;
                let mut resp = Vec::with_capacity(8);
                resp.extend_from_slice(&last_lba.to_be_bytes());
                resp.extend_from_slice(&(self.block_size as u32).to_be_bytes());
                self.sense.clear();
                CommandOutcome::DataIn(resp)
            }
            // READ(6)
            0x08 => {
                let lba =
                    (u64::from(cdb[1] & 0x1F) << 16) | (u64::from(cdb[2]) << 8) | u64::from(cdb[3]);
                let count = if cdb[4] == 0 {
                    256u32
                } else {
                    u32::from(cdb[4])
                };
                self.read_blocks(lba, count)
            }
            // READ(10)
            0x28 => {
                let lba = u64::from(u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]));
                let count = u32::from(u16::from_be_bytes([cdb[7], cdb[8]]));
                self.read_blocks(lba, count)
            }
            // READ(12)
            0xA8 => {
                let lba = u64::from(u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]));
                let count = u32::from_be_bytes([cdb[6], cdb[7], cdb[8], cdb[9]]);
                self.read_blocks(lba, count)
            }
            // READ TOC / PMA / ATIP
            0x43 => self.read_toc(cdb),
            // GET CONFIGURATION
            0x46 => {
                let alloc = usize::from(u16::from_be_bytes([
                    cdb.get(7).copied().unwrap_or(0),
                    cdb.get(8).copied().unwrap_or(0),
                ]));
                let profile: u16 = if self.backend.is_some() {
                    0x0008
                } else {
                    0x0000
                };
                let mut resp = vec![0u8; 8];
                resp[0..4].copy_from_slice(&4u32.to_be_bytes());
                resp[6..8].copy_from_slice(&profile.to_be_bytes());
                resp.truncate(alloc);
                self.sense.clear();
                CommandOutcome::DataIn(resp)
            }
            // MECHANISM STATUS
            0xBD => {
                let alloc = usize::from(u16::from_be_bytes([
                    cdb.get(8).copied().unwrap_or(0),
                    cdb.get(9).copied().unwrap_or(0),
                ]));
                let mut resp = vec![0u8; 8];
                resp.truncate(alloc);
                self.sense.clear();
                CommandOutcome::DataIn(resp)
            }
            // SEEK(6) / SEEK(10) / REZERO UNIT
            0x01 | 0x0B | 0x2B => {
                if self.backend.is_some() {
                    self.sense.clear();
                    CommandOutcome::Status(status::GOOD)
                } else {
                    self.sense.set(sense::NOT_READY, 0x3A, 0x00);
                    CommandOutcome::Status(status::CHECK_CONDITION)
                }
            }
            _ => {
                self.sense.set(sense::ILLEGAL_REQUEST, 0x20, 0x00);
                CommandOutcome::Status(status::CHECK_CONDITION)
            }
        }
    }

    fn read_blocks(&mut self, lba: u64, count: u32) -> CommandOutcome {
        if self.backend.is_none() {
            self.sense.set(sense::NOT_READY, 0x3A, 0x00);
            return CommandOutcome::Status(status::CHECK_CONDITION);
        }
        if count == 0 {
            self.sense.clear();
            return CommandOutcome::Status(status::GOOD);
        }
        let total = self.total_blocks();
        if lba.saturating_add(u64::from(count)) > total {
            self.sense.set(sense::ILLEGAL_REQUEST, 0x21, 0x00);
            return CommandOutcome::Status(status::CHECK_CONDITION);
        }
        let byte_len = (count as usize).saturating_mul(self.block_size);
        if byte_len > MAX_TRANSFER_BYTES {
            self.sense.set(sense::ILLEGAL_REQUEST, 0x24, 0x00);
            return CommandOutcome::Status(status::CHECK_CONDITION);
        }
        let mut buf = vec![0u8; byte_len];
        let offset = lba.saturating_mul(self.block_size as u64);
        let res = self.backend.as_mut().unwrap().read_at(offset, &mut buf);
        match res {
            Ok(()) => {
                self.io_ops = self.io_ops.wrapping_add(1);
                self.sense.clear();
                CommandOutcome::DataIn(buf)
            }
            Err(_) => {
                self.sense.set(sense::MEDIUM_ERROR, 0x11, 0x00);
                CommandOutcome::Status(status::CHECK_CONDITION)
            }
        }
    }

    fn finish_data_out(&mut self, op: PendingDataOut, data: &[u8]) -> u8 {
        if matches!(op, PendingDataOut::ModeSelect) {
            // Check 6-byte header (4 bytes + 8-byte block descriptor) for logical block size.
            if data.len() >= 12 && data[3] >= 8 {
                let blk_len = ((usize::from(data[9])) << 16)
                    | ((usize::from(data[10])) << 8)
                    | usize::from(data[11]);
                if blk_len == 512 || blk_len == 2048 {
                    self.block_size = blk_len;
                }
            }
        }
        self.sense.clear();
        status::GOOD
    }

    fn mode_sense(
        &mut self,
        ten_byte: bool,
        dbd: bool,
        page_code: u8,
        alloc: usize,
    ) -> CommandOutcome {
        let mut pages = Vec::new();
        let mut push_page = |code: u8| -> bool {
            match code {
                0x01 => {
                    pages.extend_from_slice(&[0x01, 0x06, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00]);
                    true
                }
                0x2A => {
                    pages.extend_from_slice(&[
                        0x2A, 0x12, 0x01, 0x00, 0x00, 0x00, 0x29, 0x00, 0x02, 0xC2, 0x00, 0x02,
                        0x00, 0x80, 0x02, 0xC2, 0x00, 0x00, 0x00, 0x00,
                    ]);
                    true
                }
                0x30 => {
                    pages.push(0x30);
                    pages.push(APPLE_MODE_PAGE_30.len() as u8);
                    pages.extend_from_slice(APPLE_MODE_PAGE_30);
                    true
                }
                _ => false,
            }
        };

        match page_code {
            0x00 => {}
            0x3F => {
                for code in [0x01, 0x2A, 0x30] {
                    push_page(code);
                }
            }
            code => {
                if !push_page(code) {
                    self.sense.set(sense::ILLEGAL_REQUEST, 0x24, 0x00);
                    return CommandOutcome::Status(status::CHECK_CONDITION);
                }
            }
        }

        let bd_len = if dbd { 0u8 } else { 8u8 };
        let medium_type = if self.backend.is_some() { 0x01 } else { 0x70 };
        let mut resp = Vec::new();
        if ten_byte {
            let total_len = (6 + usize::from(bd_len) + pages.len()) as u16;
            resp.extend_from_slice(&total_len.to_be_bytes());
            resp.push(medium_type);
            resp.push(0x80); // Read-only
            resp.push(0x00);
            resp.push(0x00);
            resp.extend_from_slice(&u16::from(bd_len).to_be_bytes());
        } else {
            let total_len = (3 + usize::from(bd_len) + pages.len()).min(255) as u8;
            resp.push(total_len);
            resp.push(medium_type);
            resp.push(0x80);
            resp.push(bd_len);
        }
        if !dbd {
            let blocks_24 = self.total_blocks().min(0x00FF_FFFF) as u32;
            resp.push(0x00);
            resp.push(((blocks_24 >> 16) & 0xFF) as u8);
            resp.push(((blocks_24 >> 8) & 0xFF) as u8);
            resp.push((blocks_24 & 0xFF) as u8);
            resp.push(0x00);
            resp.push(((self.block_size >> 16) & 0xFF) as u8);
            resp.push(((self.block_size >> 8) & 0xFF) as u8);
            resp.push((self.block_size & 0xFF) as u8);
        }
        resp.extend_from_slice(&pages);
        resp.truncate(alloc);
        self.sense.clear();
        CommandOutcome::DataIn(resp)
    }

    fn read_toc(&mut self, cdb: &[u8]) -> CommandOutcome {
        if self.backend.is_none() {
            self.sense.set(sense::NOT_READY, 0x3A, 0x00);
            return CommandOutcome::Status(status::CHECK_CONDITION);
        }
        let msf = (cdb[1] & 0x02) != 0;
        let format = cdb[2] & 0x0F;
        let start_track = cdb[6];
        let alloc = usize::from(u16::from_be_bytes([cdb[7], cdb[8]]));
        let leadout_lba = self.total_cd_sectors_2048().min(u64::from(u32::MAX)) as u32;

        let mut resp = Vec::new();
        match format {
            0 => {
                let mut entries = Vec::new();
                if start_track <= 1 {
                    entries.extend_from_slice(&[0x00, 0x14, 0x01, 0x00]);
                    entries.extend_from_slice(&encode_toc_addr(0, msf));
                }
                entries.extend_from_slice(&[0x00, 0x14, 0xAA, 0x00]);
                entries.extend_from_slice(&encode_toc_addr(leadout_lba, msf));
                let toc_len = (2 + entries.len()) as u16;
                resp.extend_from_slice(&toc_len.to_be_bytes());
                resp.push(1);
                resp.push(1);
                resp.extend_from_slice(&entries);
            }
            1 => {
                resp.extend_from_slice(&10u16.to_be_bytes());
                resp.push(1);
                resp.push(1);
                resp.extend_from_slice(&[0x00, 0x14, 0x01, 0x00]);
                resp.extend_from_slice(&encode_toc_addr(0, msf));
            }
            _ => {
                self.sense.set(sense::ILLEGAL_REQUEST, 0x24, 0x00);
                return CommandOutcome::Status(status::CHECK_CONDITION);
            }
        }
        resp.truncate(alloc);
        self.sense.clear();
        CommandOutcome::DataIn(resp)
    }
}

/// Concrete SCSI target attachable to one ID slot (`0..=6`) on a [`ScsiBus`].
pub enum ScsiDevice {
    Disk(ScsiDisk),
    Cdrom(ScsiCdrom),
}

impl ScsiDevice {
    fn execute_cdb(&mut self, cdb: &[u8], lun: u8) -> CommandOutcome {
        match self {
            Self::Disk(d) => d.execute_cdb(cdb, lun),
            Self::Cdrom(c) => c.execute_cdb(cdb, lun),
        }
    }

    fn finish_data_out(&mut self, op: PendingDataOut, data: &[u8]) -> u8 {
        match self {
            Self::Disk(d) => d.finish_data_out(op, data),
            Self::Cdrom(c) => c.finish_data_out(op, data),
        }
    }
}

/// Controller-agnostic 8-bit parallel SCSI-2 bus managing up to 7 targets (IDs `0..=6`).
pub struct ScsiBus {
    targets: [Option<ScsiDevice>; SCSI_MAX_TARGETS],
    phase: ScsiPhase,
    selected_target: Option<u8>,
    selected_lun: u8,
    msg_out_buf: Vec<u8>,
    cdb_buf: Vec<u8>,
    data_in_buf: Vec<u8>,
    data_in_pos: usize,
    data_out_buf: Vec<u8>,
    data_out_expected: usize,
    pending_data_out: PendingDataOut,
    status_byte: u8,
    msg_in_buf: Vec<u8>,
    msg_in_pos: usize,
    msg_in_next_phase: ScsiPhase,
}

impl ScsiBus {
    /// Creates an empty SCSI bus with no targets attached.
    pub fn new() -> Self {
        Self {
            targets: std::array::from_fn(|_| None),
            phase: ScsiPhase::BusFree,
            selected_target: None,
            selected_lun: 0,
            msg_out_buf: Vec::new(),
            cdb_buf: Vec::new(),
            data_in_buf: Vec::new(),
            data_in_pos: 0,
            data_out_buf: Vec::new(),
            data_out_expected: 0,
            pending_data_out: PendingDataOut::None,
            status_byte: status::GOOD,
            msg_in_buf: Vec::new(),
            msg_in_pos: 0,
            msg_in_next_phase: ScsiPhase::BusFree,
        }
    }

    /// Creates a SCSI bus populated with the provided target array (IDs `0..=6`).
    pub fn with_targets(targets: [Option<ScsiDevice>; SCSI_MAX_TARGETS]) -> Self {
        let mut bus = Self::new();
        bus.targets = targets;
        bus
    }

    pub fn attach(&mut self, id: u8, dev: ScsiDevice) {
        if let Some(slot) = self.targets.get_mut(usize::from(id)) {
            *slot = Some(dev);
        }
    }

    pub fn target(&self, id: u8) -> Option<&ScsiDevice> {
        self.targets.get(usize::from(id)).and_then(|s| s.as_ref())
    }

    pub fn target_mut(&mut self, id: u8) -> Option<&mut ScsiDevice> {
        self.targets
            .get_mut(usize::from(id))
            .and_then(|s| s.as_mut())
    }

    pub fn phase(&self) -> ScsiPhase {
        self.phase
    }

    pub fn is_busy(&self) -> bool {
        self.selected_target.is_some() && self.phase != ScsiPhase::BusFree
    }

    pub fn hdd_io_ops(&self) -> u64 {
        self.targets
            .iter()
            .filter_map(|t| match t {
                Some(ScsiDevice::Disk(d)) => Some(d.io_ops()),
                _ => None,
            })
            .fold(0u64, u64::wrapping_add)
    }

    pub fn cd_io_ops(&self) -> u64 {
        self.targets
            .iter()
            .filter_map(|t| match t {
                Some(ScsiDevice::Cdrom(c)) => Some(c.io_ops()),
                _ => None,
            })
            .fold(0u64, u64::wrapping_add)
    }

    /// Performs a SCSI bus reset, returning all targets to `BusFree`.
    pub fn reset_bus(&mut self) {
        for dev in self.targets.iter_mut().flatten() {
            if let ScsiDevice::Disk(d) = dev {
                d.flush();
            }
        }
        self.go_bus_free();
    }

    /// Attempts to select `target_id`. Returns `false` on Selection Timeout (no device at ID).
    pub fn select(&mut self, target_id: u8, with_atn: bool) -> bool {
        self.go_bus_free();
        if usize::from(target_id) >= SCSI_MAX_TARGETS
            || self.targets[usize::from(target_id)].is_none()
        {
            return false;
        }
        self.selected_target = Some(target_id);
        self.selected_lun = 0;
        self.phase = if with_atn {
            ScsiPhase::MsgOut
        } else {
            ScsiPhase::Command
        };
        true
    }

    /// Releases the bus back to `BusFree`.
    pub fn go_bus_free(&mut self) {
        self.phase = ScsiPhase::BusFree;
        self.selected_target = None;
        self.selected_lun = 0;
        self.msg_out_buf.clear();
        self.cdb_buf.clear();
        self.data_in_buf.clear();
        self.data_in_pos = 0;
        self.data_out_buf.clear();
        self.data_out_expected = 0;
        self.pending_data_out = PendingDataOut::None;
        self.status_byte = status::GOOD;
        self.msg_in_buf.clear();
        self.msg_in_pos = 0;
        self.msg_in_next_phase = ScsiPhase::BusFree;
    }

    /// Feeds outgoing message bytes during `MsgOut`. When `atn_still_asserted` is `false`,
    /// processes the accumulated message(s) and advances the bus phase.
    pub fn push_msg_out(&mut self, bytes: &[u8], atn_still_asserted: bool) -> usize {
        if self.phase != ScsiPhase::MsgOut {
            return 0;
        }
        self.msg_out_buf.extend_from_slice(bytes);
        let consumed = bytes.len();
        if !atn_still_asserted {
            self.process_msg_out();
        }
        consumed
    }

    fn process_msg_out(&mut self) {
        let msgs = std::mem::take(&mut self.msg_out_buf);
        let mut i = 0;
        while i < msgs.len() {
            let b = msgs[i];
            if (b & 0x80) != 0 {
                // IDENTIFY message: bits 2..0 select LUN.
                self.selected_lun = b & 0x07;
                i += 1;
            } else if b == msg::NOP {
                i += 1;
            } else if b == msg::ABORT || b == msg::BUS_DEVICE_RESET {
                self.go_bus_free();
                return;
            } else if b == msg::EXTENDED_MSG {
                let ext_len = usize::from(msgs.get(i + 1).copied().unwrap_or(0));
                let code = msgs.get(i + 2).copied().unwrap_or(0);
                if code == msg::EXT_SDTR && ext_len == 3 {
                    // Reply with asynchronous SDTR (offset = 0) so initiator cleanly negotiates
                    // async transfers without synchronous phase hazards.
                    let period = msgs.get(i + 3).copied().unwrap_or(50).max(50);
                    self.msg_in_buf = vec![msg::EXTENDED_MSG, 0x03, msg::EXT_SDTR, period, 0x00];
                    self.msg_in_pos = 0;
                    self.msg_in_next_phase = ScsiPhase::Command;
                    self.phase = ScsiPhase::MsgIn;
                    return;
                }
                self.msg_in_buf = vec![msg::MESSAGE_REJECT];
                self.msg_in_pos = 0;
                self.msg_in_next_phase = ScsiPhase::Command;
                self.phase = ScsiPhase::MsgIn;
                return;
            } else {
                // Unknown single-byte message: reject cleanly and continue to Command phase.
                self.msg_in_buf = vec![msg::MESSAGE_REJECT];
                self.msg_in_pos = 0;
                self.msg_in_next_phase = ScsiPhase::Command;
                self.phase = ScsiPhase::MsgIn;
                return;
            }
        }
        self.phase = ScsiPhase::Command;
    }

    /// Feeds CDB bytes during `Command` phase, returning how many bytes were consumed before the
    /// command completed and transitioned to the next phase.
    pub fn push_command(&mut self, bytes: &[u8]) -> usize {
        if self.phase != ScsiPhase::Command {
            return 0;
        }
        let mut consumed = 0;
        for &b in bytes {
            self.cdb_buf.push(b);
            consumed += 1;
            let expected = cdb_length(self.cdb_buf[0]);
            if self.cdb_buf.len() >= expected {
                self.execute_buffered_cdb();
                break;
            }
        }
        consumed
    }

    fn execute_buffered_cdb(&mut self) {
        let cdb = std::mem::take(&mut self.cdb_buf);
        let Some(tid) = self.selected_target else {
            self.go_bus_free();
            return;
        };
        let lun = if self.selected_lun != 0 {
            self.selected_lun
        } else if cdb.len() >= 2 && cdb[0] < 0x20 {
            (cdb[1] >> 5) & 0x07
        } else {
            0
        };
        let Some(dev) = self.targets[usize::from(tid)].as_mut() else {
            self.go_bus_free();
            return;
        };
        match dev.execute_cdb(&cdb, lun) {
            CommandOutcome::Status(st) => {
                self.enter_status(st);
            }
            CommandOutcome::DataIn(buf) => {
                if buf.is_empty() {
                    self.enter_status(status::GOOD);
                } else {
                    self.data_in_buf = buf;
                    self.data_in_pos = 0;
                    self.phase = ScsiPhase::DataIn;
                }
            }
            CommandOutcome::DataOut { expected, op } => {
                self.data_out_buf.clear();
                self.data_out_buf.reserve(expected.min(65536));
                self.data_out_expected = expected;
                self.pending_data_out = op;
                self.phase = ScsiPhase::DataOut;
            }
        }
    }

    /// Feeds outgoing data bytes during `DataOut` phase, returning bytes consumed.
    pub fn push_data_out(&mut self, bytes: &[u8]) -> usize {
        if self.phase != ScsiPhase::DataOut {
            return 0;
        }
        let rem = self
            .data_out_expected
            .saturating_sub(self.data_out_buf.len());
        let take = bytes.len().min(rem);
        self.data_out_buf.extend_from_slice(&bytes[..take]);
        if self.data_out_buf.len() >= self.data_out_expected {
            let payload = std::mem::take(&mut self.data_out_buf);
            let op = self.pending_data_out;
            self.pending_data_out = PendingDataOut::None;
            self.data_out_expected = 0;
            let st = match self
                .selected_target
                .and_then(|id| self.targets[usize::from(id)].as_mut())
            {
                Some(dev) => dev.finish_data_out(op, &payload),
                None => status::CHECK_CONDITION,
            };
            self.enter_status(st);
        }
        take
    }

    /// Pulls up to `dst.len()` bytes during `DataIn`, `Status`, or `MsgIn`, returning the exact
    /// number of bytes read before phase completion.
    pub fn pull_in(&mut self, expected_phase: ScsiPhase, dst: &mut [u8]) -> usize {
        if self.phase != expected_phase || dst.is_empty() {
            return 0;
        }
        match expected_phase {
            ScsiPhase::DataIn => {
                let avail = self.data_in_buf.len().saturating_sub(self.data_in_pos);
                let take = dst.len().min(avail);
                dst[..take]
                    .copy_from_slice(&self.data_in_buf[self.data_in_pos..self.data_in_pos + take]);
                self.data_in_pos += take;
                if self.data_in_pos >= self.data_in_buf.len() {
                    self.data_in_buf.clear();
                    self.data_in_pos = 0;
                    self.enter_status(status::GOOD);
                }
                take
            }
            ScsiPhase::Status => {
                dst[0] = self.status_byte;
                self.msg_in_buf = vec![msg::COMMAND_COMPLETE];
                self.msg_in_pos = 0;
                self.msg_in_next_phase = ScsiPhase::BusFree;
                self.phase = ScsiPhase::MsgIn;
                1
            }
            ScsiPhase::MsgIn => {
                let avail = self.msg_in_buf.len().saturating_sub(self.msg_in_pos);
                let take = dst.len().min(avail);
                dst[..take]
                    .copy_from_slice(&self.msg_in_buf[self.msg_in_pos..self.msg_in_pos + take]);
                self.msg_in_pos += take;
                if self.msg_in_pos >= self.msg_in_buf.len() {
                    self.msg_in_buf.clear();
                    self.msg_in_pos = 0;
                    let next = self.msg_in_next_phase;
                    self.msg_in_next_phase = ScsiPhase::BusFree;
                    if next == ScsiPhase::BusFree {
                        self.go_bus_free();
                    } else {
                        self.phase = next;
                    }
                }
                take
            }
            _ => 0,
        }
    }

    fn enter_status(&mut self, st: u8) {
        self.status_byte = st;
        self.phase = ScsiPhase::Status;
    }
}

impl Default for ScsiBus {
    fn default() -> Self {
        Self::new()
    }
}

impl Snapshotable for ScsiBus {
    fn snapshot_id(&self) -> &'static str {
        "storage.scsi-bus"
    }

    fn save_state(&self, w: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        w.write_u8(self.phase.encode())?;
        w.write_u8(self.selected_target.unwrap_or(0xFF))?;
        w.write_u8(self.selected_lun)?;
        w.write_bytes(&self.msg_out_buf)?;
        w.write_bytes(&self.cdb_buf)?;
        w.write_bytes(&self.data_in_buf)?;
        w.write_u32(self.data_in_pos as u32)?;
        w.write_bytes(&self.data_out_buf)?;
        w.write_u32(self.data_out_expected as u32)?;
        self.pending_data_out.write_snapshot(w)?;
        w.write_u8(self.status_byte)?;
        w.write_bytes(&self.msg_in_buf)?;
        w.write_u32(self.msg_in_pos as u32)?;
        w.write_u8(self.msg_in_next_phase.encode())?;

        for target in &self.targets {
            match target {
                None => w.write_u8(0)?,
                Some(ScsiDevice::Disk(d)) => {
                    w.write_u8(1)?;
                    w.write_u8(d.sense.key)?;
                    w.write_u8(d.sense.asc)?;
                    w.write_u8(d.sense.ascq)?;
                }
                Some(ScsiDevice::Cdrom(c)) => {
                    w.write_u8(2)?;
                    w.write_u32(c.block_size as u32)?;
                    w.write_u8(c.sense.key)?;
                    w.write_u8(c.sense.asc)?;
                    w.write_u8(c.sense.ascq)?;
                    w.write_u8(u8::from(c.unit_attention))?;
                    w.write_u8(u8::from(c.prevent_removal))?;
                    w.write_u8(u8::from(c.guest_ejected))?;
                }
            }
        }
        Ok(())
    }

    fn load_state(&mut self, version: u32, r: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.phase = ScsiPhase::decode(r.read_u8()?)?;
        let sel = r.read_u8()?;
        self.selected_target = (sel < SCSI_MAX_TARGETS as u8).then_some(sel);
        self.selected_lun = r.read_u8()?;
        self.msg_out_buf = read_bounded_bytes(r)?;
        self.cdb_buf = read_bounded_bytes(r)?;
        self.data_in_buf = read_bounded_bytes(r)?;
        self.data_in_pos = (r.read_u32()? as usize).min(self.data_in_buf.len());
        self.data_out_buf = read_bounded_bytes(r)?;
        self.data_out_expected = r.read_u32()? as usize;
        self.pending_data_out = PendingDataOut::read_snapshot(r)?;
        self.status_byte = r.read_u8()?;
        self.msg_in_buf = read_bounded_bytes(r)?;
        self.msg_in_pos = (r.read_u32()? as usize).min(self.msg_in_buf.len());
        self.msg_in_next_phase = ScsiPhase::decode(r.read_u8()?)?;

        for target in &mut self.targets {
            match r.read_u8()? {
                0 => {}
                1 => {
                    let key = r.read_u8()?;
                    let asc = r.read_u8()?;
                    let ascq = r.read_u8()?;
                    if let Some(ScsiDevice::Disk(d)) = target {
                        d.sense.set(key, asc, ascq);
                    }
                }
                2 => {
                    let blk = r.read_u32()? as usize;
                    let key = r.read_u8()?;
                    let asc = r.read_u8()?;
                    let ascq = r.read_u8()?;
                    let ua = r.read_u8()? != 0;
                    let lock = r.read_u8()? != 0;
                    let ej = r.read_u8()? != 0;
                    if let Some(ScsiDevice::Cdrom(c)) = target {
                        c.block_size = if blk == 512 {
                            512
                        } else {
                            SCSI_CDROM_DEFAULT_SECTOR_SIZE
                        };
                        c.sense.set(key, asc, ascq);
                        c.unit_attention = ua;
                        c.prevent_removal = lock;
                        c.guest_ejected = ej;
                    }
                }
                _ => return Err(SnapshotError::CorruptData("invalid SCSI target tag")),
            }
        }
        Ok(())
    }
}

fn cdb_length(opcode: u8) -> usize {
    match opcode >> 5 {
        0 => 6,
        1 | 2 => 10,
        4 => 16,
        5 => 12,
        _ => 6,
    }
}

fn build_inquiry(
    device_type: u8,
    removable: bool,
    vendor: &str,
    product: &str,
    revision: &str,
) -> Vec<u8> {
    let mut resp = vec![0u8; 36];
    resp[0] = device_type & 0x1F;
    resp[1] = if removable { 0x80 } else { 0x00 };
    resp[2] = 0x02; // ANSI SCSI-2
    resp[3] = 0x02; // Response data format = SCSI-2
    resp[4] = 31; // Additional length
    resp[7] = 0x10; // Sync capable bit (negotiates async cleanly via SDTR)
    write_ascii_padded(&mut resp[8..16], vendor);
    write_ascii_padded(&mut resp[16..32], product);
    write_ascii_padded(&mut resp[32..36], revision);
    resp
}

fn write_ascii_padded(dst: &mut [u8], text: &str) {
    dst.fill(b' ');
    let bytes = text.as_bytes();
    let n = bytes.len().min(dst.len());
    dst[..n].copy_from_slice(&bytes[..n]);
}

fn encode_toc_addr(lba: u32, msf: bool) -> [u8; 4] {
    if !msf {
        return lba.to_be_bytes();
    }
    let frames_total = lba.saturating_add(150);
    let m = (frames_total / (75 * 60)).min(255) as u8;
    let s = ((frames_total / 75) % 60) as u8;
    let f = (frames_total % 75) as u8;
    [0x00, m, s, f]
}

fn read_bounded_bytes(r: &mut dyn SnapshotReader) -> SnapshotResult<Vec<u8>> {
    let buf = r.read_bytes()?;
    if buf.len() > MAX_TRANSFER_BYTES {
        return Err(SnapshotError::CorruptData(
            "SCSI snapshot buffer exceeds limit",
        ));
    }
    Ok(buf)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::storage::MemoryBlock;

    #[test]
    fn scsi_disk_inquiry_mode_sense_and_read_write_roundtrip() {
        let mut bus = ScsiBus::new();
        bus.attach(
            0,
            ScsiDevice::Disk(ScsiDisk::new(Box::new(MemoryBlock::new(
                16 * 512,
                512,
                false,
            )))),
        );

        // Missing target -> selection timeout.
        assert!(!bus.select(2, false));

        // Select ID 0 with ATN -> IDENTIFY LUN 0 -> INQUIRY.
        assert!(bus.select(0, true));
        assert_eq!(bus.phase(), ScsiPhase::MsgOut);
        assert_eq!(bus.push_msg_out(&[0x80], false), 1);
        assert_eq!(bus.phase(), ScsiPhase::Command);

        let inq = [0x12, 0x00, 0x00, 0x00, 36, 0x00];
        assert_eq!(bus.push_command(&inq), 6);
        assert_eq!(bus.phase(), ScsiPhase::DataIn);
        let mut buf = [0u8; 36];
        assert_eq!(bus.pull_in(ScsiPhase::DataIn, &mut buf), 36);
        assert_eq!(buf[0], 0x00);
        assert_eq!(&buf[8..16], b"QUANTUM ");
        assert_eq!(bus.phase(), ScsiPhase::Status);
        let mut st = [0u8; 1];
        assert_eq!(bus.pull_in(ScsiPhase::Status, &mut st), 1);
        assert_eq!(st[0], status::GOOD);
        let mut m = [0u8; 1];
        assert_eq!(bus.pull_in(ScsiPhase::MsgIn, &mut m), 1);
        assert_eq!(m[0], msg::COMMAND_COMPLETE);
        assert_eq!(bus.phase(), ScsiPhase::BusFree);

        // MODE SENSE(6) Page 0x30 returns Apple copyright page for Drive Setup.
        assert!(bus.select(0, false));
        let ms = [0x1A, 0x08, 0x30, 0x00, 32, 0x00];
        assert_eq!(bus.push_command(&ms), 6);
        let mut ms_buf = [0u8; 32];
        let n = bus.pull_in(ScsiPhase::DataIn, &mut ms_buf);
        assert!(n >= 28);
        assert_eq!(&ms_buf[6..28], APPLE_MODE_PAGE_30);
        bus.go_bus_free();

        // WRITE(10) sector 3, then READ(6) sector 3.
        assert!(bus.select(0, false));
        let wr = [0x2A, 0, 0, 0, 0, 3, 0, 0, 1, 0];
        assert_eq!(bus.push_command(&wr), 10);
        assert_eq!(bus.phase(), ScsiPhase::DataOut);
        let payload = [0xA5u8; 512];
        assert_eq!(bus.push_data_out(&payload), 512);
        assert_eq!(bus.phase(), ScsiPhase::Status);
        bus.go_bus_free();

        assert!(bus.select(0, false));
        let rd = [0x08, 0, 0, 3, 1, 0];
        assert_eq!(bus.push_command(&rd), 6);
        let mut readback = [0u8; 512];
        assert_eq!(bus.pull_in(ScsiPhase::DataIn, &mut readback), 512);
        assert_eq!(readback, payload);
        assert_eq!(bus.hdd_io_ops(), 2);
    }

    #[test]
    fn scsi_cdrom_supports_512_byte_mode_select_and_guest_eject() {
        let mut raw = vec![0u8; 4 * 2048];
        raw[512..516].copy_from_slice(b"PM\x00\x00");
        let mut bus = ScsiBus::new();
        bus.attach(
            3,
            ScsiDevice::Cdrom(ScsiCdrom::new(Some(Box::new(MemoryBlock::from_bytes(
                raw, 2048, true,
            ))))),
        );

        // MODE SELECT(6) switches logical block size to 512 bytes.
        assert!(bus.select(3, false));
        assert_eq!(bus.push_command(&[0x15, 0x10, 0, 0, 12, 0]), 6);
        let mode_sel = [0, 0, 0, 8, 0, 0, 0, 0, 0, 0, 0x02, 0x00];
        assert_eq!(bus.push_data_out(&mode_sel), 12);
        assert_eq!(bus.phase(), ScsiPhase::Status);
        bus.go_bus_free();

        // READ(10) LBA 1 at 512-byte sector size reads offset 512.
        assert!(bus.select(3, false));
        assert_eq!(bus.push_command(&[0x28, 0, 0, 0, 0, 1, 0, 0, 1, 0]), 10);
        let mut sec = [0u8; 512];
        assert_eq!(bus.pull_in(ScsiPhase::DataIn, &mut sec), 512);
        assert_eq!(&sec[..4], b"PM\x00\x00");
        bus.go_bus_free();

        // Guest software eject via START STOP UNIT (LoEj=1, Start=0).
        assert!(bus.select(3, false));
        assert_eq!(bus.push_command(&[0x1B, 0, 0, 0, 0x02, 0]), 6);
        assert_eq!(bus.phase(), ScsiPhase::Status);
        bus.go_bus_free();

        let Some(ScsiDevice::Cdrom(cd)) = bus.target_mut(3) else {
            panic!("missing cdrom");
        };
        assert!(!cd.has_media());
        assert!(cd.take_guest_ejected());
        assert!(!cd.take_guest_ejected());
    }
}
