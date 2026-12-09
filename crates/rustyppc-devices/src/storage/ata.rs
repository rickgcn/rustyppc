//! ATA-4 hard disk device model (`ATA4`, 512-byte sectors, LBA28/CHS, PIO and Multiword DMA).
//!
//! Implements the task-file register state and command execution for a fixed hard disk attached
//! to an IDE channel. Underlying disk bytes live in a [`BlockBackend`] and are intentionally
//! excluded from [`Snapshotable`] state so memory/device snapshots remain compact.

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::storage::{BlockBackend, BlockError};

/// Standard ATA logical sector size in bytes.
pub const ATA_SECTOR_SIZE: usize = 512;

/// Maximum sectors per `READ MULTIPLE` / `WRITE MULTIPLE` transfer block.
const MAX_MULTIPLE_SECTORS: u8 = 16;

/// Maximum user-addressable sectors under 28-bit LBA (`2^28 - 1`, ~128 GiB).
const MAX_LBA28_SECTORS: u64 = 0x0FFF_FFFF;

/// ATA Status register bitmasks (`ATA4 §7.15`).
pub mod status {
    pub const BSY: u8 = 0x80;
    pub const DRDY: u8 = 0x40;
    pub const DF: u8 = 0x20;
    pub const DSC: u8 = 0x10;
    pub const DRQ: u8 = 0x08;
    pub const CORR: u8 = 0x04;
    pub const IDX: u8 = 0x02;
    pub const ERR: u8 = 0x01;
}

/// ATA Error register bitmasks (`ATA4 §7.10`).
pub mod error {
    pub const ICRC: u8 = 0x80;
    pub const UNC: u8 = 0x40;
    pub const MC: u8 = 0x20;
    pub const IDNF: u8 = 0x10;
    pub const MCR: u8 = 0x08;
    pub const ABRT: u8 = 0x04;
    pub const TK0NF: u8 = 0x02;
    pub const AMNF: u8 = 0x01;
}

/// Direction of a pending data transfer phase on an ATA or ATAPI device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferDir {
    /// Device supplies bytes to host (PIO read or DBDMA `INPUT`).
    Read,
    /// Host supplies bytes to device (PIO write or DBDMA `OUTPUT`).
    Write,
}

/// Active data transfer mode on an ATA/ATAPI device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferPhase {
    None,
    /// PIO data transfer (read or write) buffered in the device's internal FIFO.
    Pio(TransferDir),
    /// DBDMA stream transfer (read or write) driven by an external DMA engine.
    Dma(TransferDir),
}

/// Shared ATA/ATAPI task-file register bank (`ATA4 §7`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TaskFile {
    pub features: u8,
    pub error: u8,
    pub sector_count: u8,
    pub sector_number: u8,
    pub cyl_low: u8,
    pub cyl_high: u8,
    pub device_head: u8,
    pub status: u8,
}

impl Default for TaskFile {
    fn default() -> Self {
        Self {
            features: 0,
            error: 0x01,
            sector_count: 0x01,
            sector_number: 0x01,
            cyl_low: 0x00,
            cyl_high: 0x00,
            device_head: 0x00,
            status: status::DRDY | status::DSC,
        }
    }
}

impl TaskFile {
    pub fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.features)?;
        writer.write_u8(self.error)?;
        writer.write_u8(self.sector_count)?;
        writer.write_u8(self.sector_number)?;
        writer.write_u8(self.cyl_low)?;
        writer.write_u8(self.cyl_high)?;
        writer.write_u8(self.device_head)?;
        writer.write_u8(self.status)
    }

    pub fn load_state(&mut self, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        self.features = reader.read_u8()?;
        self.error = reader.read_u8()?;
        self.sector_count = reader.read_u8()?;
        self.sector_number = reader.read_u8()?;
        self.cyl_low = reader.read_u8()?;
        self.cyl_high = reader.read_u8()?;
        self.device_head = reader.read_u8()?;
        self.status = reader.read_u8()?;
        Ok(())
    }
}

/// Encodes an ASCII string into big-endian byte-swapped ATA `IDENTIFY` 16-bit words (`ATA4 §3.3.8`).
pub(crate) fn write_ata_string(
    words: &mut [u16],
    start_word: usize,
    word_count: usize,
    text: &str,
) {
    let bytes = text.as_bytes();
    for i in 0..word_count {
        let hi = bytes.get(i * 2).copied().unwrap_or(b' ');
        let lo = bytes.get(i * 2 + 1).copied().unwrap_or(b' ');
        words[start_word + i] = (u16::from(hi) << 8) | u16::from(lo);
    }
}

/// Computes and writes the ATA-4 `IDENTIFY` word 255 signature (`0xA5`) and integrity checksum.
pub(crate) fn finalize_identify_checksum(words: &mut [u16; 256]) -> Vec<u8> {
    words[255] = 0x00A5;
    let mut sum = 0u8;
    let mut out = Vec::with_capacity(ATA_SECTOR_SIZE);
    for &w in words.iter() {
        let [lo, hi] = w.to_le_bytes();
        sum = sum.wrapping_add(lo).wrapping_add(hi);
        out.push(lo);
        out.push(hi);
    }
    let checksum = 0u8.wrapping_sub(sum);
    out[511] = checksum;
    words[255] = (u16::from(checksum) << 8) | 0x00A5;
    out
}

/// ATA-4 fixed hard disk backed by a [`BlockBackend`].
pub struct AtaDisk {
    backend: Box<dyn BlockBackend>,
    model: String,
    serial: String,
    tf: TaskFile,
    /// Native CHS geometry derived from capacity.
    default_cylinders: u16,
    default_heads: u16,
    default_spt: u16,
    /// Current logical CHS geometry (updated by `INITIALIZE DEVICE PARAMETERS`).
    logical_heads: u16,
    logical_spt: u16,
    /// Active multi-sector block size (`0` = disabled until `SET MULTIPLE MODE`).
    multiple_sectors: u8,
    /// Active Multiword DMA mode (`0..=2`).
    active_mwdma: u8,
    write_cache_enabled: bool,
    /// Active transfer state.
    phase: TransferPhase,
    /// Active command buffer for PIO or DMA transfer.
    buf: Vec<u8>,
    buf_pos: usize,
    /// Multi-sector transfer tracking.
    cur_lba: u64,
    remaining_sectors: u32,
    chunk_sectors: u32,
    is_write: bool,
    /// Pending interrupt flag consumed by the enclosing IDE channel.
    irq_pending: bool,
    /// Total read/write transfers completed (for host storage activity telemetry).
    io_ops: u64,
}

impl AtaDisk {
    pub fn new(backend: Box<dyn BlockBackend>) -> Self {
        Self::with_identity(backend, "RustyPPC ATA Disk", "RPPC0000000000000001")
    }

    pub fn with_identity(
        backend: Box<dyn BlockBackend>,
        model: impl Into<String>,
        serial: impl Into<String>,
    ) -> Self {
        let total_sectors = (backend.size_bytes() / ATA_SECTOR_SIZE as u64).min(MAX_LBA28_SECTORS);
        let default_heads = 16u16;
        let default_spt = 63u16;
        let cyls = (total_sectors / u64::from(default_heads * default_spt)).clamp(1, 16_383) as u16;

        let mut disk = Self {
            backend,
            model: model.into(),
            serial: serial.into(),
            tf: TaskFile::default(),
            default_cylinders: cyls,
            default_heads,
            default_spt,
            logical_heads: default_heads,
            logical_spt: default_spt,
            multiple_sectors: MAX_MULTIPLE_SECTORS,
            active_mwdma: 2,
            write_cache_enabled: true,
            phase: TransferPhase::None,
            buf: Vec::new(),
            buf_pos: 0,
            cur_lba: 0,
            remaining_sectors: 0,
            chunk_sectors: 1,
            is_write: false,
            irq_pending: false,
            io_ops: 0,
        };
        disk.reset(0);
        disk
    }

    pub fn total_sectors(&self) -> u64 {
        (self.backend.size_bytes() / ATA_SECTOR_SIZE as u64).min(MAX_LBA28_SECTORS)
    }

    pub fn size_bytes(&self) -> u64 {
        self.backend.size_bytes()
    }

    pub fn is_read_only(&self) -> bool {
        self.backend.is_read_only()
    }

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

    /// Resets the drive to its ATA-4 power-on / `SRST` signature (`ATA4 §9.1`).
    pub fn reset(&mut self, dev_index: u8) {
        self.tf = TaskFile {
            features: 0,
            error: 0x01,
            sector_count: 0x01,
            sector_number: 0x01,
            cyl_low: 0x00,
            cyl_high: 0x00,
            device_head: (dev_index & 1) << 4,
            status: status::DRDY | status::DSC,
        };
        self.phase = TransferPhase::None;
        self.buf.clear();
        self.buf_pos = 0;
        self.remaining_sectors = 0;
        self.irq_pending = false;
    }

    /// Executes an ATA command written to the Command register (`+0x70`).
    pub fn execute_command(&mut self, cmd: u8) {
        self.phase = TransferPhase::None;
        self.buf.clear();
        self.buf_pos = 0;
        self.remaining_sectors = 0;
        self.tf.error = 0;

        match cmd {
            // NOP
            0x00 => self.abort_command(),
            // DEVICE RESET is ATAPI-only; ATA hard disks abort with ABRT (`ATA4 §8.8`).
            0x08 => self.abort_command(),
            // RECALIBRATE
            0x10..=0x1F => {
                self.tf.sector_number = if self.is_lba_mode() { 0 } else { 1 };
                self.tf.cyl_low = 0;
                self.tf.cyl_high = 0;
                self.tf.device_head &= 0xF0;
                self.complete_ok();
            }
            // READ SECTORS (with / without retry)
            0x20 | 0x21 => self.start_pio_transfer(false, 1),
            // WRITE SECTORS (with / without retry)
            0x30 | 0x31 => self.start_pio_transfer(true, 1),
            // READ VERIFY SECTORS
            0x40 | 0x41 => {
                let count = self.sector_count_u32();
                if let Some(lba) = self.decode_lba()
                    && lba.saturating_add(u64::from(count)) <= self.total_sectors()
                {
                    self.update_lba_regs(lba.saturating_add(u64::from(count.saturating_sub(1))));
                    self.tf.sector_count = 0;
                    self.complete_ok();
                } else {
                    self.fail_idnf();
                }
            }
            // SEEK
            0x70..=0x7F => {
                if let Some(lba) = self.decode_lba()
                    && lba < self.total_sectors()
                {
                    self.complete_ok();
                } else {
                    self.fail_idnf();
                }
            }
            // EXECUTE DEVICE DIAGNOSTIC
            0x90 => {
                let dev = (self.tf.device_head >> 4) & 1;
                self.reset(dev);
                self.irq_pending = true;
            }
            // INITIALIZE DEVICE PARAMETERS
            0x91 => {
                let spt = u16::from(self.tf.sector_count);
                let heads = u16::from((self.tf.device_head & 0x0F) + 1);
                if spt == 0 {
                    self.abort_command();
                } else {
                    self.logical_spt = spt;
                    self.logical_heads = heads;
                    self.complete_ok();
                }
            }
            // IDENTIFY PACKET DEVICE is ATAPI-only -> abort on ATA disk.
            0xA1 => self.abort_command(),
            // READ MULTIPLE
            0xC4 => {
                if self.multiple_sectors == 0 {
                    self.abort_command();
                } else {
                    self.start_pio_transfer(false, u32::from(self.multiple_sectors));
                }
            }
            // WRITE MULTIPLE
            0xC5 => {
                if self.multiple_sectors == 0 {
                    self.abort_command();
                } else {
                    self.start_pio_transfer(true, u32::from(self.multiple_sectors));
                }
            }
            // SET MULTIPLE MODE
            0xC6 => {
                let n = self.tf.sector_count;
                if n == 0 || (n <= MAX_MULTIPLE_SECTORS && n.is_power_of_two()) {
                    self.multiple_sectors = n;
                    self.complete_ok();
                } else {
                    self.abort_command();
                }
            }
            // READ DMA (with / without retry)
            0xC8 | 0xC9 => self.start_dma_transfer(false),
            // WRITE DMA (with / without retry)
            0xCA | 0xCB => self.start_dma_transfer(true),
            // STANDBY IMMEDIATE / IDLE IMMEDIATE / STANDBY / IDLE / SLEEP
            0xE0..=0xE3 | 0xE6 => self.complete_ok(),
            // CHECK POWER MODE
            0xE5 => {
                self.tf.sector_count = 0xFF; // Active or Idle mode
                self.complete_ok();
            }
            // FLUSH CACHE
            0xE7 => match self.backend.flush() {
                Ok(()) => self.complete_ok(),
                Err(_) => self.abort_command(),
            },
            // IDENTIFY DEVICE
            0xEC => {
                self.buf = self.build_identify_sector();
                self.buf_pos = 0;
                self.remaining_sectors = 0;
                self.phase = TransferPhase::Pio(TransferDir::Read);
                self.tf.status = status::DRDY | status::DSC | status::DRQ;
                self.irq_pending = true;
            }
            // SET FEATURES
            0xEF => self.exec_set_features(),
            _ => self.abort_command(),
        }
    }

    /// Reads 1, 2, or 4 little-endian bytes from the PIO data register (`+0x00`).
    pub fn read_data(&mut self, byte_len: usize) -> u32 {
        if self.phase != TransferPhase::Pio(TransferDir::Read) {
            return 0;
        }
        let mut bytes = [0u8; 4];
        let avail = self.buf.len().saturating_sub(self.buf_pos);
        let n = byte_len.min(4).min(avail);
        bytes[..n].copy_from_slice(&self.buf[self.buf_pos..self.buf_pos + n]);
        self.buf_pos += n;

        if self.buf_pos >= self.buf.len() {
            self.buf.clear();
            self.buf_pos = 0;
            if self.remaining_sectors > 0 {
                self.load_next_pio_read_chunk();
            } else {
                self.phase = TransferPhase::None;
                self.tf.status = status::DRDY | status::DSC;
            }
        }
        u32::from_le_bytes(bytes)
    }

    /// Writes 1, 2, or 4 little-endian bytes to the PIO data register (`+0x00`).
    pub fn write_data(&mut self, byte_len: usize, value: u32) {
        if self.phase != TransferPhase::Pio(TransferDir::Write) {
            return;
        }
        let bytes = value.to_le_bytes();
        let need = self.buf.len().saturating_sub(self.buf_pos);
        let n = byte_len.min(4).min(need);
        self.buf[self.buf_pos..self.buf_pos + n].copy_from_slice(&bytes[..n]);
        self.buf_pos += n;

        if self.buf_pos >= self.buf.len() {
            self.commit_pio_write_chunk();
        }
    }

    /// Supplies bytes to an active DBDMA `INPUT` transfer (`READ DMA`).
    ///
    /// Returns `Some((transferred, end_of_record))` when a DMA read is active, or `None` if idle.
    pub fn dma_read(&mut self, dst: &mut [u8]) -> Option<(usize, bool)> {
        if self.phase != TransferPhase::Dma(TransferDir::Read) {
            return None;
        }
        let avail = self.buf.len().saturating_sub(self.buf_pos);
        let n = dst.len().min(avail);
        dst[..n].copy_from_slice(&self.buf[self.buf_pos..self.buf_pos + n]);
        self.buf_pos += n;

        let done = self.buf_pos >= self.buf.len();
        if done {
            self.buf.clear();
            self.buf_pos = 0;
            self.phase = TransferPhase::None;
            self.tf.sector_count = 0;
            self.tf.status = status::DRDY | status::DSC;
            self.irq_pending = true;
        }
        Some((n, done))
    }

    /// Consumes bytes from an active DBDMA `OUTPUT` transfer (`WRITE DMA`).
    ///
    /// Returns `Some((transferred, end_of_record))` when a DMA write is active, or `None` if idle.
    pub fn dma_write(&mut self, src: &[u8]) -> Option<(usize, bool)> {
        if self.phase != TransferPhase::Dma(TransferDir::Write) {
            return None;
        }
        let need = self.buf.len().saturating_sub(self.buf_pos);
        let n = src.len().min(need);
        self.buf[self.buf_pos..self.buf_pos + n].copy_from_slice(&src[..n]);
        self.buf_pos += n;

        let done = self.buf_pos >= self.buf.len();
        if done {
            let byte_off = self.cur_lba.saturating_mul(ATA_SECTOR_SIZE as u64);
            let res = self.backend.write_at(byte_off, &self.buf);
            self.buf.clear();
            self.buf_pos = 0;
            self.phase = TransferPhase::None;
            match res {
                Ok(()) => {
                    self.io_ops = self.io_ops.saturating_add(1);
                    let sectors = self.remaining_sectors;
                    self.remaining_sectors = 0;
                    self.update_lba_regs(
                        self.cur_lba
                            .saturating_add(u64::from(sectors.saturating_sub(1))),
                    );
                    self.tf.sector_count = 0;
                    self.complete_ok();
                }
                Err(BlockError::ReadOnly) => self.abort_command(),
                Err(_) => self.fail_idnf(),
            }
        }
        Some((n, done))
    }

    fn is_lba_mode(&self) -> bool {
        (self.tf.device_head & 0x40) != 0
    }

    fn sector_count_u32(&self) -> u32 {
        if self.tf.sector_count == 0 {
            256
        } else {
            u32::from(self.tf.sector_count)
        }
    }

    fn decode_lba(&self) -> Option<u64> {
        if self.is_lba_mode() {
            let lba = u64::from(self.tf.sector_number)
                | (u64::from(self.tf.cyl_low) << 8)
                | (u64::from(self.tf.cyl_high) << 16)
                | (u64::from(self.tf.device_head & 0x0F) << 24);
            Some(lba)
        } else {
            let cyl = u64::from(self.tf.cyl_low) | (u64::from(self.tf.cyl_high) << 8);
            let head = u64::from(self.tf.device_head & 0x0F);
            let sec = u64::from(self.tf.sector_number);
            if sec == 0
                || sec > u64::from(self.logical_spt)
                || head >= u64::from(self.logical_heads)
            {
                return None;
            }
            Some(
                (cyl * u64::from(self.logical_heads) + head) * u64::from(self.logical_spt)
                    + (sec - 1),
            )
        }
    }

    fn update_lba_regs(&mut self, lba: u64) {
        if self.is_lba_mode() {
            self.tf.sector_number = (lba & 0xFF) as u8;
            self.tf.cyl_low = ((lba >> 8) & 0xFF) as u8;
            self.tf.cyl_high = ((lba >> 16) & 0xFF) as u8;
            self.tf.device_head = (self.tf.device_head & 0xF0) | (((lba >> 24) & 0x0F) as u8);
        } else {
            let spt = u64::from(self.logical_spt.max(1));
            let heads = u64::from(self.logical_heads.max(1));
            let track = lba / spt;
            let sec = (lba % spt) + 1;
            let head = track % heads;
            let cyl = track / heads;
            self.tf.sector_number = sec as u8;
            self.tf.cyl_low = (cyl & 0xFF) as u8;
            self.tf.cyl_high = ((cyl >> 8) & 0xFF) as u8;
            self.tf.device_head = (self.tf.device_head & 0xF0) | ((head & 0x0F) as u8);
        }
    }

    fn start_pio_transfer(&mut self, is_write: bool, chunk_sectors: u32) {
        let count = self.sector_count_u32();
        let Some(lba) = self.decode_lba() else {
            self.fail_idnf();
            return;
        };
        if lba.saturating_add(u64::from(count)) > self.total_sectors() {
            self.fail_idnf();
            return;
        }
        if is_write && self.backend.is_read_only() {
            self.abort_command();
            return;
        }

        self.cur_lba = lba;
        self.remaining_sectors = count;
        self.chunk_sectors = chunk_sectors.max(1);
        self.is_write = is_write;

        if is_write {
            let chunk = self.remaining_sectors.min(self.chunk_sectors) as usize;
            self.buf = vec![0u8; chunk * ATA_SECTOR_SIZE];
            self.buf_pos = 0;
            self.phase = TransferPhase::Pio(TransferDir::Write);
            self.tf.status = status::DRDY | status::DSC | status::DRQ;
        } else {
            self.load_next_pio_read_chunk();
        }
    }

    fn load_next_pio_read_chunk(&mut self) {
        let chunk = self.remaining_sectors.min(self.chunk_sectors);
        let byte_len = (chunk as usize) * ATA_SECTOR_SIZE;
        let byte_off = self.cur_lba.saturating_mul(ATA_SECTOR_SIZE as u64);
        let mut data = vec![0u8; byte_len];
        if self.backend.read_at(byte_off, &mut data).is_err() {
            self.fail_idnf();
            return;
        }
        self.io_ops = self.io_ops.saturating_add(1);
        self.cur_lba = self.cur_lba.saturating_add(u64::from(chunk));
        self.remaining_sectors -= chunk;
        self.tf.sector_count = (self.remaining_sectors & 0xFF) as u8;
        self.update_lba_regs(self.cur_lba.saturating_sub(1));
        self.buf = data;
        self.buf_pos = 0;
        self.phase = TransferPhase::Pio(TransferDir::Read);
        self.tf.status = status::DRDY | status::DSC | status::DRQ;
        self.irq_pending = true;
    }

    fn commit_pio_write_chunk(&mut self) {
        let chunk = (self.buf.len() / ATA_SECTOR_SIZE) as u32;
        let byte_off = self.cur_lba.saturating_mul(ATA_SECTOR_SIZE as u64);
        if let Err(err) = self.backend.write_at(byte_off, &self.buf) {
            self.buf.clear();
            self.buf_pos = 0;
            self.phase = TransferPhase::None;
            match err {
                BlockError::ReadOnly => self.abort_command(),
                _ => self.fail_idnf(),
            }
            return;
        }
        self.io_ops = self.io_ops.saturating_add(1);
        self.cur_lba = self.cur_lba.saturating_add(u64::from(chunk));
        self.remaining_sectors = self.remaining_sectors.saturating_sub(chunk);
        self.tf.sector_count = (self.remaining_sectors & 0xFF) as u8;
        self.update_lba_regs(self.cur_lba.saturating_sub(1));

        if self.remaining_sectors > 0 {
            let next_chunk = self.remaining_sectors.min(self.chunk_sectors) as usize;
            self.buf = vec![0u8; next_chunk * ATA_SECTOR_SIZE];
            self.buf_pos = 0;
            self.phase = TransferPhase::Pio(TransferDir::Write);
            self.tf.status = status::DRDY | status::DSC | status::DRQ;
            self.irq_pending = true;
        } else {
            self.buf.clear();
            self.buf_pos = 0;
            self.phase = TransferPhase::None;
            self.complete_ok();
        }
    }

    fn start_dma_transfer(&mut self, is_write: bool) {
        let count = self.sector_count_u32();
        let Some(lba) = self.decode_lba() else {
            self.fail_idnf();
            return;
        };
        if lba.saturating_add(u64::from(count)) > self.total_sectors() {
            self.fail_idnf();
            return;
        }
        if is_write && self.backend.is_read_only() {
            self.abort_command();
            return;
        }

        let byte_len = (count as usize) * ATA_SECTOR_SIZE;
        self.cur_lba = lba;
        self.remaining_sectors = count;
        self.is_write = is_write;
        self.buf_pos = 0;

        if is_write {
            self.buf = vec![0u8; byte_len];
            self.phase = TransferPhase::Dma(TransferDir::Write);
            self.tf.status = status::DRDY | status::DSC | status::DRQ;
        } else {
            let byte_off = lba.saturating_mul(ATA_SECTOR_SIZE as u64);
            let mut data = vec![0u8; byte_len];
            if self.backend.read_at(byte_off, &mut data).is_err() {
                self.fail_idnf();
                return;
            }
            self.io_ops = self.io_ops.saturating_add(1);
            self.update_lba_regs(lba.saturating_add(u64::from(count.saturating_sub(1))));
            self.buf = data;
            self.phase = TransferPhase::Dma(TransferDir::Read);
            self.tf.status = status::DRDY | status::DSC | status::DRQ;
        }
    }

    fn exec_set_features(&mut self) {
        match self.tf.features {
            // Enable / disable write cache.
            0x02 => {
                self.write_cache_enabled = true;
                self.complete_ok();
            }
            0x82 => {
                self.write_cache_enabled = false;
                self.complete_ok();
            }
            // Set transfer mode (`ATA4 §8.37`): accept PIO default/flow-control and MWDMA 0..2.
            0x03 => {
                let mode = self.tf.sector_count;
                let class = mode >> 3;
                let sub = mode & 0x07;
                match class {
                    0x00 | 0x01 => self.complete_ok(), // PIO default / flow-control PIO
                    0x04 if sub <= 2 => {
                        self.active_mwdma = sub;
                        self.complete_ok();
                    }
                    _ => self.abort_command(),
                }
            }
            // Enable / disable read look-ahead, revert to power-on defaults (benign no-ops).
            0x55 | 0x66 | 0xAA | 0xCC => self.complete_ok(),
            _ => self.abort_command(),
        }
    }

    fn build_identify_sector(&self) -> Vec<u8> {
        let mut w = [0u16; 256];
        let total_lba = self.total_sectors().min(u64::from(u32::MAX)) as u32;
        let cur_cyls = (self.total_sectors()
            / u64::from(self.logical_heads.max(1) * self.logical_spt.max(1)))
        .clamp(1, 16_383) as u16;
        let cur_cap =
            u32::from(cur_cyls) * u32::from(self.logical_heads) * u32::from(self.logical_spt);

        w[0] = 0x0040; // Fixed ATA disk
        w[1] = self.default_cylinders;
        w[3] = self.default_heads;
        w[6] = self.default_spt;
        write_ata_string(&mut w, 10, 10, &self.serial);
        w[20] = 0x0003; // Dual-ported multi-sector buffer
        w[21] = 512; // 256 KiB cache (512 * 512 B)
        w[22] = 4; // ECC bytes
        write_ata_string(&mut w, 23, 4, "1.0");
        write_ata_string(&mut w, 27, 20, &self.model);
        w[47] = 0x8000 | u16::from(MAX_MULTIPLE_SECTORS);
        w[49] = 0x0300; // LBA (bit 9) + DMA (bit 8) supported
        w[51] = 0x0200; // PIO data transfer cycle timing mode 2
        w[53] = 0x0003; // Words 54..58 and 64..70 valid
        w[54] = cur_cyls;
        w[55] = self.logical_heads;
        w[56] = self.logical_spt;
        w[57] = (cur_cap & 0xFFFF) as u16;
        w[58] = (cur_cap >> 16) as u16;
        w[59] = if self.multiple_sectors > 0 {
            0x0100 | u16::from(self.multiple_sectors)
        } else {
            0
        };
        w[60] = (total_lba & 0xFFFF) as u16;
        w[61] = (total_lba >> 16) as u16;
        w[63] = 0x0007 | (1u16 << (8 + u16::from(self.active_mwdma.min(2))));
        w[64] = 0x0003; // PIO modes 3 and 4 supported
        w[65] = 120; // Min Multiword DMA cycle time (ns)
        w[66] = 120; // Recommended Multiword DMA cycle time (ns)
        w[67] = 120; // Min PIO cycle time without flow control (ns)
        w[68] = 120; // Min PIO cycle time with IORDY (ns)
        w[80] = 0x001E; // ATA-1 through ATA/ATAPI-4
        w[82] = 0x0020; // Write cache supported
        w[83] = 0x4000;
        w[84] = 0x4000;
        w[85] = if self.write_cache_enabled {
            0x0020
        } else {
            0x0000
        };
        w[86] = 0x0000;
        w[87] = 0x4000;

        finalize_identify_checksum(&mut w)
    }

    fn complete_ok(&mut self) {
        self.tf.error = 0;
        self.tf.status = status::DRDY | status::DSC;
        self.irq_pending = true;
    }

    fn abort_command(&mut self) {
        self.phase = TransferPhase::None;
        self.buf.clear();
        self.buf_pos = 0;
        self.remaining_sectors = 0;
        self.tf.error = error::ABRT;
        self.tf.status = status::DRDY | status::DSC | status::ERR;
        self.irq_pending = true;
    }

    fn fail_idnf(&mut self) {
        self.phase = TransferPhase::None;
        self.buf.clear();
        self.buf_pos = 0;
        self.remaining_sectors = 0;
        self.tf.error = error::IDNF;
        self.tf.status = status::DRDY | status::DSC | status::ERR;
        self.irq_pending = true;
    }
}

impl Snapshotable for AtaDisk {
    fn snapshot_id(&self) -> &'static str {
        "storage.ata_disk"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        self.tf.save_state(writer)?;
        writer.write_u16(self.logical_heads)?;
        writer.write_u16(self.logical_spt)?;
        writer.write_u8(self.multiple_sectors)?;
        writer.write_u8(self.active_mwdma)?;
        writer.write_bool(self.write_cache_enabled)?;
        writer.write_u8(encode_phase(self.phase))?;
        writer.write_bytes(&self.buf)?;
        writer.write_u32(self.buf_pos as u32)?;
        writer.write_u64(self.cur_lba)?;
        writer.write_u32(self.remaining_sectors)?;
        writer.write_u32(self.chunk_sectors)?;
        writer.write_bool(self.is_write)?;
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
        self.logical_heads = reader.read_u16()?;
        self.logical_spt = reader.read_u16()?;
        self.multiple_sectors = reader.read_u8()?;
        self.active_mwdma = reader.read_u8()?;
        self.write_cache_enabled = reader.read_bool()?;
        self.phase = decode_phase(reader.read_u8()?)?;
        self.buf = reader.read_bytes()?;
        self.buf_pos = reader.read_u32()? as usize;
        self.cur_lba = reader.read_u64()?;
        self.remaining_sectors = reader.read_u32()?;
        self.chunk_sectors = reader.read_u32()?;
        self.is_write = reader.read_bool()?;
        self.irq_pending = reader.read_bool()?;
        Ok(())
    }
}

pub(crate) const fn encode_phase(phase: TransferPhase) -> u8 {
    match phase {
        TransferPhase::None => 0,
        TransferPhase::Pio(TransferDir::Read) => 1,
        TransferPhase::Pio(TransferDir::Write) => 2,
        TransferPhase::Dma(TransferDir::Read) => 3,
        TransferPhase::Dma(TransferDir::Write) => 4,
    }
}

pub(crate) fn decode_phase(tag: u8) -> SnapshotResult<TransferPhase> {
    match tag {
        0 => Ok(TransferPhase::None),
        1 => Ok(TransferPhase::Pio(TransferDir::Read)),
        2 => Ok(TransferPhase::Pio(TransferDir::Write)),
        3 => Ok(TransferPhase::Dma(TransferDir::Read)),
        4 => Ok(TransferPhase::Dma(TransferDir::Write)),
        _ => Err(SnapshotError::CorruptData("invalid ATA transfer phase tag")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::storage::MemoryBlock;

    #[test]
    fn identify_checksum_pio_read_write_and_dma_roundtrip() {
        let backend = Box::new(MemoryBlock::new(16 * ATA_SECTOR_SIZE, 512, false));
        let mut disk = AtaDisk::new(backend);

        // IDENTIFY DEVICE returns 512 bytes with valid checksum and LBA28 sector count = 16.
        disk.execute_command(0xEC);
        assert!(disk.irq_pending());
        assert_eq!(disk.phase(), TransferPhase::Pio(TransferDir::Read));
        let mut id = [0u8; 512];
        for i in (0..512).step_by(2) {
            let word = disk.read_data(2) as u16;
            id[i..i + 2].copy_from_slice(&word.to_le_bytes());
        }
        let sum: u8 = id.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        assert_eq!(sum, 0);
        assert_eq!(id[510], 0xA5);
        let lba_lo = u16::from_le_bytes([id[120], id[121]]);
        let lba_hi = u16::from_le_bytes([id[122], id[123]]);
        assert_eq!((u32::from(lba_hi) << 16) | u32::from(lba_lo), 16);

        // PIO WRITE SECTORS (2 sectors at LBA 3), then READ DMA back.
        disk.task_file_mut().sector_count = 2;
        disk.task_file_mut().sector_number = 3;
        disk.task_file_mut().cyl_low = 0;
        disk.task_file_mut().cyl_high = 0;
        disk.task_file_mut().device_head = 0x40; // LBA
        disk.execute_command(0x30);
        assert_eq!(disk.phase(), TransferPhase::Pio(TransferDir::Write));
        for w in 0..(2 * 256u32) {
            let val = ((w & 0xFF) << 8) | ((w ^ 0x5A) & 0xFF);
            disk.write_data(2, val);
        }
        assert_eq!(disk.phase(), TransferPhase::None);

        disk.clear_irq();
        disk.task_file_mut().sector_count = 2;
        disk.task_file_mut().sector_number = 3;
        disk.task_file_mut().cyl_low = 0;
        disk.task_file_mut().cyl_high = 0;
        disk.task_file_mut().device_head = 0x40;
        disk.execute_command(0xC8); // READ DMA
        assert_eq!(disk.phase(), TransferPhase::Dma(TransferDir::Read));
        let mut dma_buf = vec![0u8; 1024];
        assert_eq!(disk.dma_read(&mut dma_buf), Some((1024, true)));
        assert!(disk.irq_pending());
        assert_eq!(disk.phase(), TransferPhase::None);
        for w in 0..(2 * 256usize) {
            let expected = (((w & 0xFF) << 8) | ((w ^ 0x5A) & 0xFF)) as u16;
            assert_eq!(
                u16::from_le_bytes([dma_buf[w * 2], dma_buf[w * 2 + 1]]),
                expected
            );
        }

        // IDENTIFY PACKET DEVICE (0xA1) aborts on fixed ATA disk.
        disk.execute_command(0xA1);
        assert_ne!(disk.task_file().status & status::ERR, 0);
        assert_eq!(disk.task_file().error, error::ABRT);
    }
}
