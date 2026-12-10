//! Apple `heathrow-ata` IDE channel controller (`0x20000` / `0x21000`, 16-byte register stride).
//!
//! Exposes one dual-device (Master/Slave) ATA/ATAPI bus inside an Apple Mac I/O ASIC (Heathrow,
//! Paddington, or `KeyLargo`). Task-file registers sit on 16-byte boundaries in little-endian PCI
//! space, while [`DbdmaTarget`] bridges Multiword DMA transfers to the ASIC's paired DBDMA channel
//! (Heathrow channels 11 and 12).

use std::sync::Arc;

use rustyppc_core::bus::{BusFault, BusResult};
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::dma::dbdma::{DbdmaStreamResult, DbdmaTarget};
use crate::storage::BlockBackend;
use crate::storage::ata::{AtaDisk, TaskFile, TransferPhase, status};
use crate::storage::atapi::AtapiCdrom;

/// Register offsets within one Apple `heathrow-ata` 4 KiB channel aperture.
pub mod reg {
    pub const DATA: u64 = 0x000;
    pub const ERROR_FEATURES: u64 = 0x010;
    pub const SECTOR_COUNT: u64 = 0x020;
    pub const SECTOR_NUMBER: u64 = 0x030;
    pub const CYL_LOW: u64 = 0x040;
    pub const CYL_HIGH: u64 = 0x050;
    pub const DEVICE_HEAD: u64 = 0x060;
    pub const STATUS_CMD: u64 = 0x070;
    pub const ALT_STATUS_DEV_CTRL: u64 = 0x160;
    pub const TIMING_CONFIG: u64 = 0x200;
    pub const IRQ_CONTROL: u64 = 0x300;
}

/// Device Control register bitmasks (`ATA4 §7.6`).
mod dev_ctrl {
    /// Interrupt disable (`1` = mask channel IRQ line).
    pub const NIEN: u8 = 0x02;
    /// Software reset (`1` = assert reset, `1 -> 0` edge completes reset).
    pub const SRST: u8 = 0x04;
}

/// Device attached to a Master (`0`) or Slave (`1`) slot on an [`AppleIdeChannel`].
pub enum IdeDevice {
    Disk(AtaDisk),
    Cdrom(AtapiCdrom),
}

impl IdeDevice {
    const fn snapshot_tag(&self) -> u8 {
        match self {
            Self::Disk(_) => 1,
            Self::Cdrom(_) => 2,
        }
    }

    pub fn reset(&mut self, dev_index: u8) {
        match self {
            Self::Disk(d) => d.reset(dev_index),
            Self::Cdrom(c) => c.reset(dev_index),
        }
    }

    pub fn task_file(&self) -> &TaskFile {
        match self {
            Self::Disk(d) => d.task_file(),
            Self::Cdrom(c) => c.task_file(),
        }
    }

    pub fn task_file_mut(&mut self) -> &mut TaskFile {
        match self {
            Self::Disk(d) => d.task_file_mut(),
            Self::Cdrom(c) => c.task_file_mut(),
        }
    }

    pub fn phase(&self) -> TransferPhase {
        match self {
            Self::Disk(d) => d.phase(),
            Self::Cdrom(c) => c.phase(),
        }
    }

    pub fn irq_pending(&self) -> bool {
        match self {
            Self::Disk(d) => d.irq_pending(),
            Self::Cdrom(c) => c.irq_pending(),
        }
    }

    pub fn clear_irq(&mut self) {
        match self {
            Self::Disk(d) => d.clear_irq(),
            Self::Cdrom(c) => c.clear_irq(),
        }
    }

    pub fn io_ops(&self) -> u64 {
        match self {
            Self::Disk(d) => d.io_ops(),
            Self::Cdrom(c) => c.io_ops(),
        }
    }

    pub fn execute_command(&mut self, cmd: u8) {
        match self {
            Self::Disk(d) => d.execute_command(cmd),
            Self::Cdrom(c) => c.execute_command(cmd),
        }
    }

    pub fn read_data(&mut self, byte_width: usize) -> u32 {
        match self {
            Self::Disk(d) => d.read_data(byte_width),
            Self::Cdrom(c) => c.read_data(byte_width),
        }
    }

    pub fn write_data(&mut self, byte_width: usize, value: u32) {
        match self {
            Self::Disk(d) => d.write_data(byte_width, value),
            Self::Cdrom(c) => c.write_data(byte_width, value),
        }
    }

    pub fn dma_read(&mut self, dst: &mut [u8]) -> Option<(usize, bool)> {
        match self {
            Self::Disk(d) => d.dma_read(dst),
            Self::Cdrom(c) => c.dma_read(dst),
        }
    }

    pub fn dma_write(&mut self, src: &[u8]) -> Option<(usize, bool)> {
        match self {
            Self::Disk(d) => d.dma_write(src),
            Self::Cdrom(c) => c.dma_write(src),
        }
    }

    pub fn as_cdrom(&self) -> Option<&AtapiCdrom> {
        match self {
            Self::Cdrom(c) => Some(c),
            Self::Disk(_) => None,
        }
    }

    pub fn as_cdrom_mut(&mut self) -> Option<&mut AtapiCdrom> {
        match self {
            Self::Cdrom(c) => Some(c),
            Self::Disk(_) => None,
        }
    }
}

/// Simulated hardware command completion latency for ATA/ATAPI PIO commands (50 us).
///
/// Prevents synchronous `INTRQ` delivery inside the guest store instruction that wrote
/// `STATUS_CMD` or completed a PIO data phase, giving drivers time to unwind their
/// command-issue critical section before the completion interrupt fires.
pub const IDE_CMD_LATENCY_NS: u64 = 50_000;

/// One Apple `heathrow-ata` IDE channel hosting up to two devices (Master and Slave).
pub struct AppleIdeChannel {
    bus_id: u8,
    drives: [Option<IdeDevice>; 2],
    selected: usize,
    dev_ctrl: u8,
    timing_reg: u32,
    irq_ctrl: u32,
    irq_deadline: Option<VirtTime>,
    irq: Option<Arc<dyn IrqSink>>,
    irq_id: IrqId,
    trace: Arc<dyn TraceSink>,
}

impl AppleIdeChannel {
    /// Creates an Apple IDE channel with the given Master/Slave drives and level-triggered IRQ line.
    pub fn new(
        bus_id: u8,
        drives: [Option<IdeDevice>; 2],
        irq: Option<Arc<dyn IrqSink>>,
        irq_id: IrqId,
    ) -> Self {
        let mut ch = Self {
            bus_id,
            drives,
            selected: 0,
            dev_ctrl: 0,
            timing_reg: 0,
            irq_ctrl: 0,
            irq_deadline: None,
            irq,
            irq_id,
            trace: Arc::new(NullTrace),
        };
        ch.reset();
        ch
    }

    pub fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        self.trace = trace;
    }

    pub fn bus_id(&self) -> u8 {
        self.bus_id
    }

    pub fn drive(&self, idx: usize) -> Option<&IdeDevice> {
        self.drives.get(idx).and_then(|slot| slot.as_ref())
    }

    pub fn drive_mut(&mut self, idx: usize) -> Option<&mut IdeDevice> {
        self.drives.get_mut(idx).and_then(|slot| slot.as_mut())
    }

    /// Inserts removable media into an ATAPI CD-ROM drive at slot `idx` (`0` = Master, `1` = Slave).
    pub fn insert_media(
        &mut self,
        idx: usize,
        backend: Box<dyn BlockBackend>,
    ) -> Result<(), &'static str> {
        let Some(drive) = self.drive_mut(idx) else {
            return Err("IDE slot is empty");
        };
        let Some(cd) = drive.as_cdrom_mut() else {
            return Err("IDE slot does not hold a removable ATAPI CD-ROM");
        };
        cd.insert_media(backend);
        Ok(())
    }

    /// Ejects removable media from an ATAPI CD-ROM drive at slot `idx`.
    pub fn eject_media(&mut self, idx: usize) -> Result<(), &'static str> {
        let Some(drive) = self.drive_mut(idx) else {
            return Err("IDE slot is empty");
        };
        let Some(cd) = drive.as_cdrom_mut() else {
            return Err("IDE slot does not hold a removable ATAPI CD-ROM");
        };
        cd.eject_media();
        Ok(())
    }

    /// Consumes and returns `true` if the guest software-ejected the CD-ROM in slot `idx`.
    pub fn take_guest_ejected(&mut self, idx: usize) -> bool {
        self.drive_mut(idx)
            .and_then(IdeDevice::as_cdrom_mut)
            .is_some_and(AtapiCdrom::take_guest_ejected)
    }

    /// Cumulative completed I/O operations across both drives on this channel.
    pub fn total_io_ops(&self) -> u64 {
        self.drives
            .iter()
            .flatten()
            .map(IdeDevice::io_ops)
            .fold(0u64, u64::saturating_add)
    }

    /// Cumulative completed I/O operations on ATA hard disks attached to this channel.
    pub fn hdd_io_ops(&self) -> u64 {
        self.drives
            .iter()
            .filter_map(|d| match d {
                Some(IdeDevice::Disk(disk)) => Some(disk.io_ops()),
                _ => None,
            })
            .fold(0u64, u64::saturating_add)
    }

    /// Cumulative completed I/O operations on ATAPI optical drives attached to this channel.
    pub fn cd_io_ops(&self) -> u64 {
        self.drives
            .iter()
            .filter_map(|d| match d {
                Some(IdeDevice::Cdrom(cd)) => Some(cd.io_ops()),
                _ => None,
            })
            .fold(0u64, u64::saturating_add)
    }

    /// Resets the channel controller and all attached drives.
    pub fn reset(&mut self) {
        self.selected = 0;
        self.dev_ctrl = 0;
        self.timing_reg = 0;
        self.irq_ctrl = 0;
        self.irq_deadline = None;
        for (idx, slot) in self.drives.iter_mut().enumerate() {
            if let Some(drive) = slot.as_mut() {
                drive.reset(idx as u8);
            }
        }
        self.sync_irq();
    }

    /// Advances deferred command completion timers and asserts `INTRQ` once due.
    pub fn tick(&mut self, now: VirtTime) {
        if self.irq_deadline.is_some_and(|deadline| now >= deadline) {
            self.irq_deadline = None;
            self.sync_irq();
        }
    }

    /// Next scheduled virtual-time deadline for deferred command completion, if any.
    pub fn next_deadline(&self, _now: VirtTime) -> Option<VirtTime> {
        self.irq_deadline
    }

    /// Returns `true` when the currently selected drive has an active DBDMA transfer phase.
    pub fn is_dma_active(&self) -> bool {
        self.drives[self.selected]
            .as_ref()
            .is_some_and(|d| matches!(d.phase(), TransferPhase::Dma(_)))
    }

    /// Reads an IDE channel register at `offset` (`0x000..=0xFFF`) in little-endian PCI order.
    pub fn read(&mut self, offset: u64, size: AccessSize, now: VirtTime) -> BusResult<u64> {
        match offset {
            0x000..=0x003 => {
                let was_pending = self.selected_irq_pending();
                let Some(drive) = self.drives[self.selected].as_mut() else {
                    return Ok(0);
                };
                let val = drive.read_data(size.byte_len());
                if !was_pending && self.selected_irq_pending() {
                    self.irq_deadline = Some(now.saturating_add(IDE_CMD_LATENCY_NS));
                }
                self.sync_irq();
                Ok(u64::from(val) & size.mask())
            }
            reg::ERROR_FEATURES => Ok(self.read_selected_tf(|tf| tf.error)),
            reg::SECTOR_COUNT => Ok(self.read_selected_tf(|tf| tf.sector_count)),
            reg::SECTOR_NUMBER => Ok(self.read_selected_tf(|tf| tf.sector_number)),
            reg::CYL_LOW => Ok(self.read_selected_tf(|tf| tf.cyl_low)),
            reg::CYL_HIGH => Ok(self.read_selected_tf(|tf| tf.cyl_high)),
            reg::DEVICE_HEAD => Ok(self.read_selected_tf(|tf| tf.device_head)),
            reg::STATUS_CMD => {
                let val = self.read_status(true);
                Ok(u64::from(val))
            }
            reg::ALT_STATUS_DEV_CTRL => {
                let val = self.read_status(false);
                Ok(u64::from(val))
            }
            0x200..=0x203 => read_le_word(self.timing_reg, offset, size),
            0x300..=0x303 => {
                let mut reg_val = self.irq_ctrl & !0x4000_0000;
                if self.irq_deadline.is_none() && self.selected_irq_pending() {
                    reg_val |= 0x4000_0000;
                }
                read_le_word(reg_val, offset, size)
            }
            _ => Ok(0),
        }
    }

    /// Writes an IDE channel register at `offset` (`0x000..=0xFFF`) in little-endian PCI order.
    ///
    /// Returns `Ok(true)` when the write armed or advanced an active DMA transfer so the
    /// enclosing Mac I/O ASIC can immediately step the paired DBDMA channel.
    pub fn write(
        &mut self,
        offset: u64,
        size: AccessSize,
        value: u64,
        now: VirtTime,
    ) -> BusResult<bool> {
        let byte = value as u8;
        match offset {
            0x000..=0x003 => {
                let was_pending = self.selected_irq_pending();
                if let Some(drive) = self.drives[self.selected].as_mut() {
                    drive.write_data(size.byte_len(), value as u32);
                    let dma_active = matches!(drive.phase(), TransferPhase::Dma(_));
                    if !was_pending && self.selected_irq_pending() {
                        self.irq_deadline = Some(now.saturating_add(IDE_CMD_LATENCY_NS));
                    }
                    self.sync_irq();
                    return Ok(dma_active);
                }
                Ok(false)
            }
            reg::ERROR_FEATURES => {
                for drive in self.drives.iter_mut().flatten() {
                    drive.task_file_mut().features = byte;
                }
                Ok(false)
            }
            reg::SECTOR_COUNT => {
                for drive in self.drives.iter_mut().flatten() {
                    drive.task_file_mut().sector_count = byte;
                }
                Ok(false)
            }
            reg::SECTOR_NUMBER => {
                for drive in self.drives.iter_mut().flatten() {
                    drive.task_file_mut().sector_number = byte;
                }
                Ok(false)
            }
            reg::CYL_LOW => {
                for drive in self.drives.iter_mut().flatten() {
                    drive.task_file_mut().cyl_low = byte;
                }
                Ok(false)
            }
            reg::CYL_HIGH => {
                for drive in self.drives.iter_mut().flatten() {
                    drive.task_file_mut().cyl_high = byte;
                }
                Ok(false)
            }
            reg::DEVICE_HEAD => {
                self.selected = usize::from((byte >> 4) & 1);
                for drive in self.drives.iter_mut().flatten() {
                    drive.task_file_mut().device_head = byte;
                }
                self.sync_irq();
                Ok(false)
            }
            reg::STATUS_CMD => {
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
                            "ide{}.{} cmd={byte:#04X}",
                            self.bus_id, self.selected
                        )),
                    );
                }
                let dma_active = if let Some(drive) = self.drives[self.selected].as_mut() {
                    drive.execute_command(byte);
                    matches!(drive.phase(), TransferPhase::Dma(_))
                } else {
                    false
                };
                self.irq_deadline = if self.selected_irq_pending() {
                    Some(now.saturating_add(IDE_CMD_LATENCY_NS))
                } else {
                    None
                };
                self.sync_irq();
                Ok(dma_active)
            }
            reg::ALT_STATUS_DEV_CTRL => {
                let prev_srst = (self.dev_ctrl & dev_ctrl::SRST) != 0;
                let next_srst = (byte & dev_ctrl::SRST) != 0;
                self.dev_ctrl = byte;
                if prev_srst && !next_srst {
                    self.selected = 0;
                    self.irq_deadline = None;
                    for (idx, slot) in self.drives.iter_mut().enumerate() {
                        if let Some(drive) = slot.as_mut() {
                            drive.reset(idx as u8);
                        }
                    }
                }
                self.sync_irq();
                Ok(false)
            }
            0x200..=0x203 => {
                write_le_word(&mut self.timing_reg, offset, size, value)?;
                Ok(false)
            }
            0x300..=0x303 => {
                write_le_word(&mut self.irq_ctrl, offset, size, value)?;
                Ok(false)
            }
            _ => Ok(false),
        }
    }

    fn read_selected_tf(&self, f: impl FnOnce(&TaskFile) -> u8) -> u64 {
        self.drives[self.selected]
            .as_ref()
            .map_or(0, |d| u64::from(f(d.task_file())))
    }

    fn read_status(&mut self, clear_irq: bool) -> u8 {
        let srst = (self.dev_ctrl & dev_ctrl::SRST) != 0;
        let Some(drive) = self.drives[self.selected].as_mut() else {
            // Unpopulated slot: return 0x00 (BSY=0, DRDY=0) so probes never spin on BSY.
            return 0x00;
        };
        if srst || self.irq_deadline.is_some() {
            return status::BSY;
        }
        if clear_irq {
            drive.clear_irq();
            self.sync_irq();
        }
        self.drives[self.selected]
            .as_ref()
            .map_or(0x00, |d| d.task_file().status)
    }

    fn selected_irq_pending(&self) -> bool {
        self.drives[self.selected]
            .as_ref()
            .is_some_and(IdeDevice::irq_pending)
    }

    fn sync_irq(&self) {
        let Some(ref irq) = self.irq else {
            return;
        };
        let enabled = (self.dev_ctrl & dev_ctrl::NIEN) == 0;
        let high = enabled && self.irq_deadline.is_none() && self.selected_irq_pending();
        irq.set_level(self.irq_id, high);
    }
}

impl DbdmaTarget for AppleIdeChannel {
    fn dma_read(&mut self, _key: u8, buf: &mut [u8], _is_last: bool) -> DbdmaStreamResult {
        let Some(drive) = self.drives[self.selected].as_mut() else {
            return DbdmaStreamResult::Stalled;
        };
        match drive.dma_read(buf) {
            Some((transferred, end_of_record)) => {
                self.sync_irq();
                DbdmaStreamResult::Progress {
                    transferred,
                    end_of_record,
                }
            }
            None => DbdmaStreamResult::Stalled,
        }
    }

    fn dma_write(&mut self, _key: u8, buf: &[u8], _is_last: bool) -> DbdmaStreamResult {
        let Some(drive) = self.drives[self.selected].as_mut() else {
            return DbdmaStreamResult::Stalled;
        };
        match drive.dma_write(buf) {
            Some((transferred, end_of_record)) => {
                self.sync_irq();
                DbdmaStreamResult::Progress {
                    transferred,
                    end_of_record,
                }
            }
            None => DbdmaStreamResult::Stalled,
        }
    }
}

impl Snapshotable for AppleIdeChannel {
    fn snapshot_id(&self) -> &'static str {
        "storage.apple_ide"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.bus_id)?;
        writer.write_u8(self.selected as u8)?;
        writer.write_u8(self.dev_ctrl)?;
        writer.write_u32(self.timing_reg)?;
        writer.write_u32(self.irq_ctrl)?;
        writer.write_u64(self.irq_deadline.map_or(u64::MAX, VirtTime::as_nanos))?;
        for slot in &self.drives {
            match slot {
                None => writer.write_u8(0)?,
                Some(IdeDevice::Disk(disk)) => {
                    writer.write_u8(1)?;
                    writer.write_u32(disk.snapshot_version())?;
                    disk.save_state(writer)?;
                }
                Some(IdeDevice::Cdrom(cd)) => {
                    writer.write_u8(2)?;
                    writer.write_u32(cd.snapshot_version())?;
                    cd.save_state(writer)?;
                }
            }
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
        let saved_bus = reader.read_u8()?;
        if saved_bus != self.bus_id {
            return Err(SnapshotError::CorruptData("IDE bus_id mismatch"));
        }
        self.selected = usize::from(reader.read_u8()? & 1);
        self.dev_ctrl = reader.read_u8()?;
        self.timing_reg = reader.read_u32()?;
        self.irq_ctrl = reader.read_u32()?;
        let deadline_ns = reader.read_u64()?;
        self.irq_deadline = (deadline_ns != u64::MAX).then(|| VirtTime::from_nanos(deadline_ns));

        for slot in &mut self.drives {
            let tag = reader.read_u8()?;
            let cur_tag = slot.as_ref().map_or(0, IdeDevice::snapshot_tag);
            if tag != cur_tag {
                return Err(SnapshotError::CorruptData(
                    "IDE drive slot configuration mismatch",
                ));
            }
            match slot {
                None => {}
                Some(IdeDevice::Disk(disk)) => {
                    let ver = reader.read_u32()?;
                    disk.load_state(ver, reader)?;
                }
                Some(IdeDevice::Cdrom(cd)) => {
                    let ver = reader.read_u32()?;
                    cd.load_state(ver, reader)?;
                }
            }
        }
        self.sync_irq();
        Ok(())
    }
}

fn read_le_word(word: u32, offset: u64, size: AccessSize) -> BusResult<u64> {
    let lane = (offset & 3) as u32;
    let bytes = size.byte_len() as u32;
    if lane + bytes > 4 {
        return Err(BusFault::TransferError);
    }
    Ok(u64::from(word >> (lane * 8)) & size.mask())
}

fn write_le_word(word: &mut u32, offset: u64, size: AccessSize, value: u64) -> BusResult<()> {
    let lane = (offset & 3) as u32;
    let bytes = size.byte_len() as u32;
    if lane + bytes > 4 {
        return Err(BusFault::TransferError);
    }
    let shift = lane * 8;
    let mask = (size.mask() as u32) << shift;
    *word = (*word & !mask) | (((value as u32) << shift) & mask);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dma::dbdma::{DbdmaChannel, cmd, cond, key, reg as dma_reg, status as dma_status};
    use crate::irq::heathrow::{HeathrowIrq, line};
    use crate::storage::MemoryBlock;
    use crate::storage::ata::ATA_SECTOR_SIZE;
    use rustyppc_core::addr::PhysAddr;
    use rustyppc_core::bus::DmaBus;
    use std::sync::Mutex;

    struct TestRam(Mutex<Vec<u8>>);

    impl TestRam {
        fn new(size: usize) -> Self {
            Self(Mutex::new(vec![0; size]))
        }
    }

    impl DmaBus for TestRam {
        fn read_bytes(&self, addr: PhysAddr, dst: &mut [u8]) -> BusResult<()> {
            let guard = self.0.lock().unwrap();
            let start = addr.raw() as usize;
            let end = start.checked_add(dst.len()).ok_or(BusFault::Unmapped)?;
            if end > guard.len() {
                return Err(BusFault::Unmapped);
            }
            dst.copy_from_slice(&guard[start..end]);
            Ok(())
        }

        fn write_bytes(&self, addr: PhysAddr, src: &[u8]) -> BusResult<()> {
            let mut guard = self.0.lock().unwrap();
            let start = addr.raw() as usize;
            let end = start.checked_add(src.len()).ok_or(BusFault::Unmapped)?;
            if end > guard.len() {
                return Err(BusFault::Unmapped);
            }
            guard[start..end].copy_from_slice(src);
            Ok(())
        }
    }

    fn write_desc(ram: &TestRam, addr: u32, req_count: u16, command: u16, buf_pa: u32) {
        let mut raw = [0u8; 16];
        raw[0..2].copy_from_slice(&req_count.to_le_bytes());
        raw[2..4].copy_from_slice(&command.to_le_bytes());
        raw[4..8].copy_from_slice(&buf_pa.to_le_bytes());
        ram.write_bytes(PhysAddr::from_u32(addr), &raw).unwrap();
    }

    #[test]
    fn empty_slave_returns_zero_and_dbdma_transfers_sectors() {
        let irq = Arc::new(HeathrowIrq::new());
        let irq_sink: Arc<dyn IrqSink> = irq.clone();
        let disk = AtaDisk::new(Box::new(MemoryBlock::new(
            8 * ATA_SECTOR_SIZE,
            ATA_SECTOR_SIZE as u32,
            false,
        )));
        let mut ch = AppleIdeChannel::new(
            0,
            [Some(IdeDevice::Disk(disk)), None],
            Some(irq_sink.clone()),
            line::IDE0,
        );
        let now = VirtTime::ZERO;

        // Selecting empty Slave must report Status=0x00 and AltStatus=0x00 (never BSY).
        ch.write(reg::DEVICE_HEAD, AccessSize::U8, 0x10, now)
            .unwrap();
        assert_eq!(ch.read(reg::STATUS_CMD, AccessSize::U8, now).unwrap(), 0x00);
        assert_eq!(
            ch.read(reg::ALT_STATUS_DEV_CTRL, AccessSize::U8, now)
                .unwrap(),
            0x00
        );

        // Switch back to Master, arm WRITE DMA (2 sectors at LBA 1) and run DBDMA OUTPUT_LAST.
        let ram = TestRam::new(0x4000);
        let mut payload = vec![0u8; 2 * ATA_SECTOR_SIZE];
        for (i, b) in payload.iter_mut().enumerate() {
            *b = (i.wrapping_mul(13) ^ 0xA5) as u8;
        }
        ram.write_bytes(PhysAddr::from_u32(0x1000), &payload)
            .unwrap();

        let out_cmd = (u16::from(cmd::OUTPUT_LAST) << 12)
            | (u16::from(key::STREAM0) << 8)
            | (u16::from(cond::ALWAYS) << 4);
        let stop_cmd = u16::from(cmd::STOP) << 12;
        write_desc(&ram, 0x0100, 1024, out_cmd, 0x1000);
        write_desc(&ram, 0x0110, 0, stop_cmd, 0);

        let mut dma_ch = DbdmaChannel::new(11, Some(irq_sink), IrqId(2));
        dma_ch
            .write_reg(dma_reg::COMMAND_PTR_LO, AccessSize::U32, 0x0100)
            .unwrap();
        let run_val = ((u32::from(dma_status::RUN) | u32::from(dma_status::WAKE)) << 16)
            | u32::from(dma_status::RUN);
        dma_ch
            .write_reg(
                dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                u64::from(run_val),
            )
            .unwrap();

        ch.write(reg::SECTOR_COUNT, AccessSize::U8, 2, now).unwrap();
        ch.write(reg::SECTOR_NUMBER, AccessSize::U8, 1, now)
            .unwrap();
        ch.write(reg::CYL_LOW, AccessSize::U8, 0, now).unwrap();
        ch.write(reg::CYL_HIGH, AccessSize::U8, 0, now).unwrap();
        ch.write(reg::DEVICE_HEAD, AccessSize::U8, 0x40, now)
            .unwrap();
        assert!(
            ch.write(reg::STATUS_CMD, AccessSize::U8, 0xCA, now)
                .unwrap()
        );
        dma_ch.step(&ram, &mut ch, now);
        assert_eq!(ch.read(reg::STATUS_CMD, AccessSize::U8, now).unwrap(), 0x50);

        // Read back with READ DMA into 0x2000 via DBDMA INPUT_LAST.
        let in_cmd = (u16::from(cmd::INPUT_LAST) << 12)
            | (u16::from(key::STREAM0) << 8)
            | (u16::from(cond::ALWAYS) << 4);
        write_desc(&ram, 0x0200, 1024, in_cmd, 0x2000);
        write_desc(&ram, 0x0210, 0, stop_cmd, 0);
        let clear_run = u32::from(dma_status::RUN) << 16;
        dma_ch
            .write_reg(
                dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                u64::from(clear_run),
            )
            .unwrap();
        dma_ch
            .write_reg(dma_reg::COMMAND_PTR_LO, AccessSize::U32, 0x0200)
            .unwrap();
        dma_ch
            .write_reg(
                dma_reg::CHANNEL_CONTROL,
                AccessSize::U32,
                u64::from(run_val),
            )
            .unwrap();

        ch.write(reg::SECTOR_COUNT, AccessSize::U8, 2, now).unwrap();
        ch.write(reg::SECTOR_NUMBER, AccessSize::U8, 1, now)
            .unwrap();
        ch.write(reg::DEVICE_HEAD, AccessSize::U8, 0x40, now)
            .unwrap();
        assert!(
            ch.write(reg::STATUS_CMD, AccessSize::U8, 0xC8, now)
                .unwrap()
        );
        dma_ch.step(&ram, &mut ch, now);

        let mut got = vec![0u8; 1024];
        ram.read_bytes(PhysAddr::from_u32(0x2000), &mut got)
            .unwrap();
        assert_eq!(got, payload);
        assert_eq!(ch.total_io_ops(), 2);
    }

    #[test]
    fn deferred_pio_irq_masks_status_until_deadline_and_survives_snapshot() {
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

        let make_channel = || {
            let irq = Arc::new(HeathrowIrq::new());
            let irq_sink: Arc<dyn IrqSink> = irq.clone();
            let disk = AtaDisk::new(Box::new(MemoryBlock::new(
                4 * ATA_SECTOR_SIZE,
                ATA_SECTOR_SIZE as u32,
                false,
            )));
            let ch = AppleIdeChannel::new(
                0,
                [Some(IdeDevice::Disk(disk)), None],
                Some(irq_sink),
                line::IDE0,
            );
            (ch, irq)
        };

        let (mut ch, irq) = make_channel();
        let t0 = VirtTime::from_nanos(1_000);
        ch.write(reg::STATUS_CMD, AccessSize::U8, 0xEC, t0).unwrap();

        // Before deadline: BSY is reported, IRQ is masked, and irq_ctrl bit 30 is 0.
        assert_eq!(ch.read(reg::STATUS_CMD, AccessSize::U8, t0).unwrap(), 0x80);
        assert_eq!(
            irq.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << line::IDE0.0),
            0
        );
        assert_eq!(
            ch.read(0x300, AccessSize::U32, t0).unwrap() & 0x4000_0000,
            0
        );
        let deadline = ch.next_deadline(t0).expect("deferred IDE deadline");
        assert_eq!(deadline, t0.saturating_add(IDE_CMD_LATENCY_NS));

        // Round-trip snapshot while deferred and verify completion fires at deadline.
        let mut snap = MemSnap {
            data: Vec::new(),
            pos: 0,
        };
        ch.save_state(&mut snap).unwrap();

        let (mut restored, restored_irq) = make_channel();
        restored
            .load_state(ch.snapshot_version(), &mut snap)
            .unwrap();
        assert_eq!(restored.next_deadline(t0), Some(deadline));
        assert_eq!(
            restored.read(reg::STATUS_CMD, AccessSize::U8, t0).unwrap(),
            0x80
        );

        restored.tick(deadline);
        assert_eq!(restored.next_deadline(deadline), None);
        assert_ne!(
            restored_irq.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << line::IDE0.0),
            0
        );
        assert_ne!(
            restored.read(0x300, AccessSize::U32, deadline).unwrap() & 0x4000_0000,
            0
        );
        // Reading Status returns DRDY|DSC|DRQ (0x58) and clears the IDE0 IRQ line.
        assert_eq!(
            restored
                .read(reg::STATUS_CMD, AccessSize::U8, deadline)
                .unwrap(),
            0x58
        );
        assert_eq!(
            restored_irq.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << line::IDE0.0),
            0
        );
    }
}
