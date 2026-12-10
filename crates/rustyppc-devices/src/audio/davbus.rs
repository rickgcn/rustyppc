//! Apple Mac I/O `DAVBus` serial audio interface controller and external codec contract.
//!
//! Models the motherboard-resident `DAVBus` register block and `DBDMA` bridge found inside Apple
//! Mac I/O ASICs (such as Heathrow at `BAR0 + 0x14000..=0x14FFF`, `IRQ 17`, `DBDMA` Channels 8
//! and 9):
//! - `+0x00` `SOUND_CTRL`: sample-rate divider, subframe enables, and W1C `PORTCHG`/`ERROR` IRQs.
//! - `+0x10` `CODEC_CTRL`: 32-bit serial control frame forwarded to the attached [`DavBusCodec`].
//! - `+0x20` `CODEC_STATUS` (RO): 32-bit status word returned by the attached [`DavBusCodec`]
//!   (reads `0` when no external codec is installed).
//! - `+0x30` `CLIP_COUNT` (RC): saturating clip counter cleared on read.
//! - `+0x40` `BYTE_SWAP`: bit `0` selects little-endian (`1`) vs big-endian (`0`) 16-bit PCM.
//! - `+0x50` `FRAME_COUNT`: monotonic stereo audio frame counter.
//!
//! External codec chips (such as Apple `Screamer` on the `Whisper` personality card) plug into
//! [`DavBusController`] via the [`DavBusCodec`] trait without coupling the Mac I/O ASIC to any
//! specific codec register map or host audio sink.
//!
//! # Unimplemented Hardware Scope
//!
//! - **Live microphone / line-in capture**: Capture `DBDMA` Channel 9 is paced at the configured
//!   sample rate and supplies PCM silence rather than capturing host audio input.
//! - **Multi-subframe routing**: Only Subframe 0 stereo 16-bit PCM playback is unpacked and
//!   forwarded to [`DavBusCodec::push_stereo_pcm`].

use std::sync::Arc;

use rustyppc_core::bus::BusResult;
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::dma::dbdma::{DbdmaStreamResult, DbdmaTarget};

/// Stereo frames consumed per paced `DBDMA` burst (`256` stereo frames = `1024` bytes, ~5.8 ms at
/// `44.1 kHz`).
pub const AUDIO_CHUNK_FRAMES: usize = 256;
/// Byte budget per paced stereo 16-bit `DBDMA` burst (`AUDIO_CHUNK_FRAMES * 4`).
pub const AUDIO_CHUNK_BYTES: usize = AUDIO_CHUNK_FRAMES * 4;

/// Relative MMIO offsets inside the Mac I/O `DAVBus` register window (`+0x00..=+0x5F`).
pub mod reg {
    pub const SOUND_CTRL: u64 = 0x00;
    pub const CODEC_CTRL: u64 = 0x10;
    pub const CODEC_STATUS: u64 = 0x20;
    pub const CLIP_COUNT: u64 = 0x30;
    pub const BYTE_SWAP: u64 = 0x40;
    pub const FRAME_COUNT: u64 = 0x50;
}

/// `SOUND_CTRL` bit definitions.
mod sound_ctrl {
    pub const RATE_SHIFT: u32 = 8;
    pub const RATE_MASK: u32 = 0x07 << RATE_SHIFT;
    pub const ERROR: u32 = 1 << 11;
    pub const PORTCHG: u32 = 1 << 12;
    pub const ERROR_IE: u32 = 1 << 13;
    pub const PORTCHG_IE: u32 = 1 << 14;
    pub const W1C_MASK: u32 = PORTCHG | ERROR;
}

/// Hardware sample-rate table indexed by `SOUND_CTRL[10:8]`.
const SAMPLE_RATES_HZ: [u32; 8] = [44_100, 29_400, 22_050, 17_640, 14_700, 11_025, 8_820, 7_350];

/// External codec ASIC attached to a Mac I/O [`DavBusController`] over the 5-wire `DAVBus` link.
pub trait DavBusCodec: Send + Snapshotable {
    /// Returns the 32-bit `CODEC_STATUS` word shifted back by the external codec.
    fn read_status(&self) -> u32;

    /// Handles a 32-bit `CODEC_CTRL` serial control frame written by the host.
    fn write_control(&mut self, control_word: u32, now: VirtTime);

    /// Returns `true` when the codec has an active host audio output consumer attached.
    ///
    /// Returning `false` allows [`DavBusController`] to skip PCM frame unpacking while still
    /// pacing `DBDMA` descriptors and `FRAME_COUNT`.
    fn is_output_connected(&self) -> bool {
        false
    }

    /// Receives unpacked, host-endian interleaved stereo `[L0, R0, ...]` 16-bit PCM samples from
    /// `DAVBus` Subframe 0 at `sample_rate_hz`.
    fn push_stereo_pcm(&mut self, sample_rate_hz: u32, interleaved_stereo: &[i16]);

    /// Attaches a trace sink for codec-specific register diagnostics.
    fn set_trace(&mut self, _trace: Arc<dyn TraceSink>) {}

    /// Resets codec registers (and clears any buffered output on `hard` reset).
    fn reset(&mut self, hard: bool);
}

/// Physical address layout of the enclosing Mac I/O `BAR0` and its `DAVBus` register sub-window,
/// used to route `DBDMA` `LOAD_QUAD`/`STORE_QUAD` register descriptors cleanly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DavBusMmioWindow {
    pub macio_base: u32,
    pub macio_len: u32,
    pub davbus_offset: u32,
    pub davbus_len: u32,
}

/// Mac I/O onboard `DAVBus` serial audio controller (`SOUND_CTRL`, `BYTE_SWAP`, `FRAME_COUNT`,
/// and `DBDMA` Ch 8/9 bridge) with an optional pluggable external [`DavBusCodec`].
pub struct DavBusController {
    sound_ctrl: u32,
    codec_ctrl: u32,
    clip_count: u32,
    byte_swap: bool,
    frame_count: u32,
    /// Trailing 1..=3 bytes carried across unaligned `DBDMA` playback chunks.
    out_carry: [u8; 4],
    out_carry_len: usize,
    codec: Option<Box<dyn DavBusCodec>>,
    irq_sink: Option<Arc<dyn IrqSink>>,
    irq_id: IrqId,
    trace: Arc<dyn TraceSink>,
    now: VirtTime,
    last_traced_rate: u32,
}

impl DavBusController {
    pub fn new(
        irq_sink: Option<Arc<dyn IrqSink>>,
        irq_id: IrqId,
        codec: Option<Box<dyn DavBusCodec>>,
    ) -> Self {
        Self {
            sound_ctrl: 0,
            codec_ctrl: 0,
            clip_count: 0,
            byte_swap: false,
            frame_count: 0,
            out_carry: [0; 4],
            out_carry_len: 0,
            codec,
            irq_sink,
            irq_id,
            trace: Arc::new(NullTrace),
            now: VirtTime::ZERO,
            last_traced_rate: 0,
        }
    }

    /// Returns `true` when an external codec is attached to the `DAVBus` link.
    pub fn has_codec(&self) -> bool {
        self.codec.is_some()
    }

    pub fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        if let Some(codec) = self.codec.as_deref_mut() {
            codec.set_trace(Arc::clone(&trace));
        }
        self.trace = trace;
    }

    pub fn set_now(&mut self, now: VirtTime) {
        self.now = now;
    }

    pub fn reset(&mut self, hard: bool) {
        self.sound_ctrl = 0;
        self.codec_ctrl = 0;
        self.clip_count = 0;
        self.byte_swap = false;
        self.frame_count = 0;
        self.out_carry = [0; 4];
        self.out_carry_len = 0;
        self.last_traced_rate = 0;
        if let Some(codec) = self.codec.as_deref_mut() {
            codec.reset(hard);
        }
        self.sync_irq();
    }

    /// Returns the currently programmed PCM sample rate in Hz (`SOUND_CTRL[10:8]`).
    #[inline]
    pub fn sample_rate_hz(&self) -> u32 {
        let code = ((self.sound_ctrl & sound_ctrl::RATE_MASK) >> sound_ctrl::RATE_SHIFT) as usize;
        SAMPLE_RATES_HZ[code & 0x07]
    }

    /// Returns the virtual-time duration of one paced [`AUDIO_CHUNK_FRAMES`] DMA burst in
    /// nanoseconds at the currently programmed sample rate.
    #[inline]
    pub fn chunk_period_ns(&self) -> u64 {
        let rate = u64::from(self.sample_rate_hz());
        ((AUDIO_CHUNK_FRAMES as u64) * 1_000_000_000) / rate
    }

    /// Reads a register inside the `DAVBus` MMIO window (`rel = offset - davbus_offset`).
    pub fn read(&mut self, rel: u64, size: AccessSize) -> BusResult<u64> {
        let reg_base = rel & !0x0F;
        let word = match reg_base {
            reg::SOUND_CTRL => self.sound_ctrl,
            reg::CODEC_CTRL => self.codec_ctrl & !(1 << 24), // BUSY always clear
            reg::CODEC_STATUS => self.codec.as_deref().map_or(0, DavBusCodec::read_status),
            reg::CLIP_COUNT => {
                let count = self.clip_count;
                self.clip_count = 0;
                count
            }
            reg::BYTE_SWAP => u32::from(self.byte_swap),
            reg::FRAME_COUNT => self.frame_count,
            _ => 0,
        };
        Ok(extract_le_lane(word, rel, size))
    }

    /// Writes a register inside the `DAVBus` MMIO window (`rel = offset - davbus_offset`).
    pub fn write(&mut self, rel: u64, size: AccessSize, value: u64) -> BusResult<()> {
        let reg_base = rel & !0x0F;
        let lane = (rel & 3) as u32;
        let mask = (size.mask() as u32) << (lane * 8);
        let shifted = ((value as u32) << (lane * 8)) & mask;

        match reg_base {
            reg::SOUND_CTRL => {
                let w1c = shifted & sound_ctrl::W1C_MASK;
                let rw_mask = mask & !sound_ctrl::W1C_MASK;
                self.sound_ctrl = (self.sound_ctrl & !rw_mask & !w1c) | (shifted & rw_mask);
                self.sync_irq();
                if self
                    .trace
                    .is_enabled(TraceSubsystem::AUDIO, TraceLevel::Debug)
                {
                    self.trace.record(
                        self.now,
                        None,
                        TraceSubsystem::AUDIO,
                        TraceLevel::Debug,
                        TraceKind::Text(format!("DAVBus SOUND_CTRL <- {:#010X}", self.sound_ctrl)),
                    );
                }
                let rate = self.sample_rate_hz();
                if rate != self.last_traced_rate {
                    self.last_traced_rate = rate;
                    if self
                        .trace
                        .is_enabled(TraceSubsystem::AUDIO, TraceLevel::Info)
                    {
                        self.trace.record(
                            self.now,
                            None,
                            TraceSubsystem::AUDIO,
                            TraceLevel::Info,
                            TraceKind::Text(format!("DAVBus sample rate: {rate} Hz")),
                        );
                    }
                }
            }
            reg::CODEC_CTRL => {
                self.codec_ctrl = (self.codec_ctrl & !mask) | shifted;
                if let Some(codec) = self.codec.as_deref_mut() {
                    codec.write_control(self.codec_ctrl, self.now);
                }
            }
            reg::BYTE_SWAP => {
                let mut cur = u32::from(self.byte_swap);
                cur = (cur & !mask) | shifted;
                self.byte_swap = (cur & 1) != 0;
            }
            reg::FRAME_COUNT => {
                self.frame_count = (self.frame_count & !mask) | shifted;
            }
            _ => {}
        }
        Ok(())
    }

    /// Creates a paced playback [`DbdmaTarget`] adapter capped at `budget_bytes` for one
    /// `AUDIO_OUT` step.
    pub fn playback_target(
        &mut self,
        budget_bytes: usize,
        window: DavBusMmioWindow,
    ) -> DavBusPlaybackTarget<'_> {
        DavBusPlaybackTarget {
            davbus: self,
            window,
            remaining_bytes: budget_bytes,
            pcm_buf: Vec::with_capacity(AUDIO_CHUNK_FRAMES * 2),
            deferred_mmio_writes: Vec::new(),
        }
    }

    /// Creates a paced capture [`DbdmaTarget`] adapter capped at `budget_bytes` for one
    /// `AUDIO_IN` step, supplying PCM silence.
    pub fn capture_target(
        &mut self,
        budget_bytes: usize,
        window: DavBusMmioWindow,
    ) -> DavBusCaptureTarget<'_> {
        DavBusCaptureTarget {
            davbus: self,
            window,
            remaining_bytes: budget_bytes,
            deferred_mmio_writes: Vec::new(),
        }
    }

    /// Clears residual carry bytes when `AUDIO_OUT` stops.
    pub fn flush_playback_carry(&mut self) {
        self.out_carry_len = 0;
    }

    fn decode_pcm_bytes(&mut self, bytes: &[u8], out: &mut Vec<i16>) {
        if self
            .codec
            .as_deref()
            .is_none_or(|c| !c.is_output_connected())
        {
            // Track alignment carry and frame counter even when no codec/output is active.
            let total = self.out_carry_len + bytes.len();
            self.frame_count = self.frame_count.wrapping_add((total / 4) as u32);
            let rem = total & 3;
            if rem == 0 {
                self.out_carry_len = 0;
            } else if bytes.len() >= rem {
                self.out_carry[..rem].copy_from_slice(&bytes[bytes.len() - rem..]);
                self.out_carry_len = rem;
            } else {
                let start = self.out_carry_len;
                self.out_carry[start..start + bytes.len()].copy_from_slice(bytes);
                self.out_carry_len = rem;
            }
            return;
        }

        let le = self.byte_swap;
        let mut frames_decoded = 0u32;
        let mut decode_frame = |f: [u8; 4], out: &mut Vec<i16>| {
            frames_decoded = frames_decoded.wrapping_add(1);
            let raw_l = if le {
                i16::from_le_bytes([f[0], f[1]])
            } else {
                i16::from_be_bytes([f[0], f[1]])
            };
            let raw_r = if le {
                i16::from_le_bytes([f[2], f[3]])
            } else {
                i16::from_be_bytes([f[2], f[3]])
            };
            out.push(raw_l);
            out.push(raw_r);
        };

        let mut slice = bytes;
        if self.out_carry_len > 0 {
            let need = 4 - self.out_carry_len;
            if slice.len() < need {
                self.out_carry[self.out_carry_len..self.out_carry_len + slice.len()]
                    .copy_from_slice(slice);
                self.out_carry_len += slice.len();
                return;
            }
            self.out_carry[self.out_carry_len..4].copy_from_slice(&slice[..need]);
            let frame = self.out_carry;
            self.out_carry_len = 0;
            decode_frame(frame, out);
            slice = &slice[need..];
        }

        let (chunks, tail) = slice.as_chunks::<4>();
        for &frame in chunks {
            decode_frame(frame, out);
        }
        if !tail.is_empty() {
            self.out_carry[..tail.len()].copy_from_slice(tail);
            self.out_carry_len = tail.len();
        }
        self.frame_count = self.frame_count.wrapping_add(frames_decoded);
    }

    fn sync_irq(&self) {
        let Some(ref irq) = self.irq_sink else {
            return;
        };
        let portchg = (self.sound_ctrl & sound_ctrl::PORTCHG) != 0
            && (self.sound_ctrl & sound_ctrl::PORTCHG_IE) != 0;
        let error = (self.sound_ctrl & sound_ctrl::ERROR) != 0
            && (self.sound_ctrl & sound_ctrl::ERROR_IE) != 0;
        irq.set_level(self.irq_id, portchg || error);
    }
}

/// Paced playback [`DbdmaTarget`] for Mac I/O `AUDIO_OUT`.
pub struct DavBusPlaybackTarget<'a> {
    davbus: &'a mut DavBusController,
    window: DavBusMmioWindow,
    remaining_bytes: usize,
    pcm_buf: Vec<i16>,
    deferred_mmio_writes: Vec<(u64, AccessSize, u32)>,
}

impl DavBusPlaybackTarget<'_> {
    /// Submits any decoded stereo samples from this DMA burst to the attached [`DavBusCodec`] and
    /// returns any Mac I/O `BAR0`-relative `STORE_QUAD` writes targeting registers outside
    /// `DAVBus` (such as sibling `DBDMA` channel control registers).
    pub fn finish(self) -> Vec<(u64, AccessSize, u32)> {
        if !self.pcm_buf.is_empty() {
            let rate = self.davbus.sample_rate_hz();
            if let Some(codec) = self.davbus.codec.as_deref_mut() {
                codec.push_stereo_pcm(rate, &self.pcm_buf);
            }
        }
        self.deferred_mmio_writes
    }
}

fn davbus_reg_read(
    davbus: &mut DavBusController,
    window: DavBusMmioWindow,
    addr: u32,
    size: AccessSize,
) -> Option<u32> {
    let rel = addr.checked_sub(window.macio_base)?;
    if rel >= window.macio_len {
        return None;
    }
    let davbus_end = window.davbus_offset.saturating_add(window.davbus_len);
    if (window.davbus_offset..davbus_end).contains(&rel) {
        davbus
            .read(u64::from(rel - window.davbus_offset), size)
            .ok()
            .map(|v| v as u32)
    } else {
        Some(0)
    }
}

fn davbus_reg_write(
    davbus: &mut DavBusController,
    window: DavBusMmioWindow,
    deferred_mmio_writes: &mut Vec<(u64, AccessSize, u32)>,
    addr: u32,
    size: AccessSize,
    value: u32,
) -> bool {
    let Some(rel) = addr.checked_sub(window.macio_base) else {
        return false;
    };
    if rel >= window.macio_len {
        return false;
    }
    let davbus_end = window.davbus_offset.saturating_add(window.davbus_len);
    if (window.davbus_offset..davbus_end).contains(&rel) {
        davbus
            .write(
                u64::from(rel - window.davbus_offset),
                size,
                u64::from(value),
            )
            .is_ok()
    } else {
        deferred_mmio_writes.push((u64::from(rel), size, value));
        true
    }
}

impl DbdmaTarget for DavBusPlaybackTarget<'_> {
    fn dma_read(&mut self, _key: u8, _buf: &mut [u8], _is_last: bool) -> DbdmaStreamResult {
        DbdmaStreamResult::Stalled
    }

    fn dma_write(&mut self, _key: u8, buf: &[u8], _is_last: bool) -> DbdmaStreamResult {
        if self.remaining_bytes == 0 {
            return DbdmaStreamResult::Stalled;
        }
        let take = buf.len().min(self.remaining_bytes);
        if take == 0 {
            return DbdmaStreamResult::Stalled;
        }
        self.davbus
            .decode_pcm_bytes(&buf[..take], &mut self.pcm_buf);
        self.remaining_bytes -= take;
        DbdmaStreamResult::Progress {
            transferred: take,
            end_of_record: false,
        }
    }

    fn reg_read(&mut self, addr: u32, size: AccessSize) -> Option<u32> {
        davbus_reg_read(self.davbus, self.window, addr, size)
    }

    fn reg_write(&mut self, addr: u32, size: AccessSize, value: u32) -> bool {
        davbus_reg_write(
            self.davbus,
            self.window,
            &mut self.deferred_mmio_writes,
            addr,
            size,
            value,
        )
    }
}

/// Paced silence capture [`DbdmaTarget`] for Mac I/O `AUDIO_IN`.
pub struct DavBusCaptureTarget<'a> {
    davbus: &'a mut DavBusController,
    window: DavBusMmioWindow,
    remaining_bytes: usize,
    deferred_mmio_writes: Vec<(u64, AccessSize, u32)>,
}

impl DavBusCaptureTarget<'_> {
    /// Returns any Mac I/O `BAR0`-relative `STORE_QUAD` writes targeting registers outside
    /// `DAVBus` (such as Ch 9 atomically starting Ch 8 `AUDIO_OUT` via `CHANNEL_CONTROL`).
    pub fn finish(self) -> Vec<(u64, AccessSize, u32)> {
        self.deferred_mmio_writes
    }
}

impl DbdmaTarget for DavBusCaptureTarget<'_> {
    fn dma_read(&mut self, _key: u8, buf: &mut [u8], _is_last: bool) -> DbdmaStreamResult {
        if self.remaining_bytes == 0 {
            return DbdmaStreamResult::Stalled;
        }
        let take = buf.len().min(self.remaining_bytes);
        if take == 0 {
            return DbdmaStreamResult::Stalled;
        }
        buf[..take].fill(0);
        self.remaining_bytes -= take;
        DbdmaStreamResult::Progress {
            transferred: take,
            end_of_record: false,
        }
    }

    fn dma_write(&mut self, _key: u8, _buf: &[u8], _is_last: bool) -> DbdmaStreamResult {
        DbdmaStreamResult::Stalled
    }

    fn reg_read(&mut self, addr: u32, size: AccessSize) -> Option<u32> {
        davbus_reg_read(self.davbus, self.window, addr, size)
    }

    fn reg_write(&mut self, addr: u32, size: AccessSize, value: u32) -> bool {
        davbus_reg_write(
            self.davbus,
            self.window,
            &mut self.deferred_mmio_writes,
            addr,
            size,
            value,
        )
    }
}

impl Snapshotable for DavBusController {
    fn snapshot_id(&self) -> &'static str {
        "audio.davbus"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.sound_ctrl)?;
        writer.write_u32(self.codec_ctrl)?;
        writer.write_u32(self.clip_count)?;
        writer.write_bool(self.byte_swap)?;
        writer.write_u32(self.frame_count)?;
        writer.write_bytes(&self.out_carry[..self.out_carry_len])?;
        match self.codec.as_deref() {
            Some(codec) => {
                writer.write_bool(true)?;
                writer.write_bytes(codec.snapshot_id().as_bytes())?;
                writer.write_u32(codec.snapshot_version())?;
                codec.save_state(writer)
            }
            None => writer.write_bool(false),
        }
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.sound_ctrl = reader.read_u32()?;
        self.codec_ctrl = reader.read_u32()?;
        self.clip_count = reader.read_u32()?;
        self.byte_swap = reader.read_bool()?;
        self.frame_count = reader.read_u32()?;
        let carry = reader.read_bytes()?;
        if carry.len() > 3 {
            return Err(SnapshotError::CorruptData("davbus carry exceeds 3 bytes"));
        }
        self.out_carry = [0; 4];
        self.out_carry[..carry.len()].copy_from_slice(&carry);
        self.out_carry_len = carry.len();
        let has_codec = reader.read_bool()?;
        match (has_codec, self.codec.as_deref_mut()) {
            (false, None) => {}
            (true, Some(codec)) => {
                let id = reader.read_bytes()?;
                let codec_ver = reader.read_u32()?;
                if codec.snapshot_id().as_bytes() != id.as_slice() {
                    return Err(SnapshotError::CorruptData(
                        "davbus codec snapshot_id mismatch",
                    ));
                }
                codec.load_state(codec_ver, reader)?;
            }
            _ => {
                return Err(SnapshotError::CorruptData(
                    "davbus codec attachment mismatch",
                ));
            }
        }
        self.last_traced_rate = 0;
        self.sync_irq();
        Ok(())
    }
}

#[inline]
fn extract_le_lane(word: u32, rel: u64, size: AccessSize) -> u64 {
    let shift = ((rel & 3) * 8) as u32;
    u64::from(word.wrapping_shr(shift)) & size.mask()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::irq::heathrow::{HeathrowIrq, line};

    const TEST_WINDOW: DavBusMmioWindow = DavBusMmioWindow {
        macio_base: 0xF300_0000,
        macio_len: 0x0008_0000,
        davbus_offset: 0x0001_4000,
        davbus_len: 0x0000_1000,
    };

    #[test]
    fn empty_davbus_reports_zero_status_and_drains_dbdma_silently() {
        let irq = Arc::new(HeathrowIrq::new());
        let mut davbus = DavBusController::new(Some(irq), line::AUDIO, None);

        assert!(!davbus.has_codec());
        assert_eq!(davbus.read(reg::CODEC_STATUS, AccessSize::U32).unwrap(), 0);
        assert_eq!(davbus.sample_rate_hz(), 44_100);

        // CODEC_CTRL writes clear BUSY immediately and never hang without a codec.
        davbus
            .write(reg::CODEC_CTRL, AccessSize::U32, (1 << 24) | (7 << 12) | 1)
            .unwrap();
        assert_eq!(
            davbus.read(reg::CODEC_CTRL, AccessSize::U32).unwrap() & (1 << 24),
            0
        );
        assert_eq!(davbus.read(reg::CODEC_STATUS, AccessSize::U32).unwrap(), 0);

        // DBDMA playback still advances FRAME_COUNT cleanly with no codec attached.
        let mut frame = Vec::new();
        frame.extend_from_slice(&12_000i16.to_be_bytes());
        frame.extend_from_slice(&(-12_000i16).to_be_bytes());
        {
            let mut tgt = davbus.playback_target(AUDIO_CHUNK_BYTES, TEST_WINDOW);
            assert_eq!(
                tgt.dma_write(0, &frame, true),
                DbdmaStreamResult::Progress {
                    transferred: 4,
                    end_of_record: false
                }
            );
            tgt.finish();
        }
        assert_eq!(davbus.read(reg::FRAME_COUNT, AccessSize::U32).unwrap(), 1);
    }
}
