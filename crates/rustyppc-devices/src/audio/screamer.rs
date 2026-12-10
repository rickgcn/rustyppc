//! Apple `Screamer` / `AWACS` 16-bit stereo audio codec and DMA interface (`G3DEVNOTE §2–3`).
//!
//! Mapped inside Apple Heathrow at `BAR0` offsets `0x14000..=0x14FFF` (`IRQ 17` for codec status
//! interrupts, `DBDMA` Channel 8 for stereo PCM playback, Channel 9 for capture):
//! - `+0x00` `SOUND_CTRL`: sample-rate divider, subframe enables, and W1C `PORTCHG`/`ERROR` IRQs.
//! - `+0x10` `CODEC_CTRL`: 8 shadow 12-bit codec registers (`0..=7`: input gain, mute/routing,
//!   headphone attenuation, internal speaker attenuation, and Screamer extended controls).
//! - `+0x20` `CODEC_STATUS` (RO): `VALID` (`bit 22`), `Screamer Rev 3` (`0x3000`), Crystal
//!   manufacturer code (`0x0100`), and jack sense bits.
//! - `+0x30` `CLIP_COUNT` (RC): saturating clip counter cleared on read.
//! - `+0x40` `BYTE_SWAP`: bit `0` selects little-endian (`1`) vs big-endian (`0`) 16-bit PCM.
//!
//! # Unimplemented Hardware Scope
//!
//! - **Live microphone / line-in capture**: Capture `DBDMA` Channel 9 is paced at the configured
//!   sample rate and supplies PCM silence rather than capturing host audio input.
//! - **Analog playthrough and multi-subframe mixing**: Only Subframe 0 stereo 16-bit PCM playback
//!   is mixed and forwarded to [`AudioSink`]; CD-ROM / PCI analog loopthrough is not emulated.

use std::sync::Arc;

use rustyppc_core::bus::BusResult;
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::audio::{AudioSink, NullAudio};
use crate::dma::dbdma::{DbdmaStreamResult, DbdmaTarget};

/// Stereo frames consumed per paced `DBDMA` burst (`256` stereo frames = `1024` bytes, ~5.8 ms at
/// `44.1 kHz`).
pub const AUDIO_CHUNK_FRAMES: usize = 256;
/// Byte budget per paced stereo 16-bit `DBDMA` burst (`AUDIO_CHUNK_FRAMES * 4`).
pub const AUDIO_CHUNK_BYTES: usize = AUDIO_CHUNK_FRAMES * 4;

/// Relative MMIO offsets inside the Screamer register window (`0x14000..=0x14FFF`).
pub mod reg {
    pub const SOUND_CTRL: u64 = 0x00;
    pub const CODEC_CTRL: u64 = 0x10;
    pub const CODEC_STATUS: u64 = 0x20;
    pub const CLIP_COUNT: u64 = 0x30;
    pub const BYTE_SWAP: u64 = 0x40;
    pub const FRAME_COUNT: u64 = 0x50;
}

/// `SOUND_CTRL` bit definitions (`Apple AWACS / Screamer`).
mod sound_ctrl {
    pub const RATE_SHIFT: u32 = 8;
    pub const RATE_MASK: u32 = 0x07 << RATE_SHIFT;
    pub const ERROR: u32 = 1 << 11;
    pub const PORTCHG: u32 = 1 << 12;
    pub const ERROR_IE: u32 = 1 << 13;
    pub const PORTCHG_IE: u32 = 1 << 14;
    pub const W1C_MASK: u32 = PORTCHG | ERROR;
}

/// `CODEC_CTRL` shadow register 1 mute bits.
mod codec_reg1 {
    pub const RECALIBRATE: u16 = 1 << 2;
    pub const MUTE_SPEAKER: u16 = 1 << 7;
    pub const MUTE_HEADPHONE: u16 = 1 << 9;
}

/// `CODEC_STATUS` constant identity: `VALID` (bit 22) | `Screamer Rev 3` (`0x3000`) |
/// `Crystal` manufacturer (`0x0100`), headphones unplugged (`sense = 0`).
const CODEC_STATUS_IDENTITY: u32 = 0x0040_3100;

/// Hardware sample-rate table indexed by `SOUND_CTRL[10:8]`.
const SAMPLE_RATES_HZ: [u32; 8] = [44_100, 29_400, 22_050, 17_640, 14_700, 11_025, 8_820, 7_350];

/// Q15 linear gain table for Screamer's 4-bit attenuation steps (`0..=15`, `-1.5 dB` per step).
///
/// Computed as `round(32768 * 10^(-1.5 * step / 20))`, where `0` is unity (`0 dB`).
const ATTEN_Q15: [i32; 16] = [
    32_768, 27_571, 23_198, 19_519, 16_423, 13_818, 11_627, 9_783, 8_231, 6_926, 5_827, 4_903,
    4_125, 3_471, 2_920, 2_457,
];

/// Apple `Screamer` / `AWACS` audio controller.
pub struct ScreamerAudio {
    sound_ctrl: u32,
    codec_ctrl: u32,
    codec_regs: [u16; 8],
    clip_count: u32,
    byte_swap: bool,
    frame_count: u32,
    /// Trailing 1..=3 bytes carried across unaligned `DBDMA` playback chunks.
    out_carry: [u8; 4],
    out_carry_len: usize,
    irq_sink: Option<Arc<dyn IrqSink>>,
    irq_id: IrqId,
    sink: Arc<dyn AudioSink>,
    trace: Arc<dyn TraceSink>,
    now: VirtTime,
    last_traced_rate: u32,
}

impl ScreamerAudio {
    pub fn new(
        irq_sink: Option<Arc<dyn IrqSink>>,
        irq_id: IrqId,
        sink: Option<Arc<dyn AudioSink>>,
    ) -> Self {
        Self {
            sound_ctrl: 0,
            codec_ctrl: 0,
            codec_regs: [0; 8],
            clip_count: 0,
            byte_swap: false,
            frame_count: 0,
            out_carry: [0; 4],
            out_carry_len: 0,
            irq_sink,
            irq_id,
            sink: sink.unwrap_or_else(|| Arc::new(NullAudio)),
            trace: Arc::new(NullTrace),
            now: VirtTime::ZERO,
            last_traced_rate: 0,
        }
    }

    pub fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        self.trace = trace;
    }

    pub fn set_now(&mut self, now: VirtTime) {
        self.now = now;
    }

    pub fn reset(&mut self, hard: bool) {
        self.sound_ctrl = 0;
        self.codec_ctrl = 0;
        self.codec_regs = [0; 8];
        self.clip_count = 0;
        self.byte_swap = false;
        self.frame_count = 0;
        self.out_carry = [0; 4];
        self.out_carry_len = 0;
        self.last_traced_rate = 0;
        self.sync_irq();
        if hard {
            self.sink.clear();
        }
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

    /// Returns the effective `(left_q15, right_q15)` output gain after applying mute and
    /// attenuation registers (`Reg 1`, `Reg 2`, `Reg 4`).
    pub fn effective_output_gain_q15(&self) -> (i32, i32) {
        let reg1 = self.codec_regs[1];
        let spk_muted = (reg1 & codec_reg1::MUTE_SPEAKER) != 0;
        let hp_muted = (reg1 & codec_reg1::MUTE_HEADPHONE) != 0;
        if spk_muted && hp_muted {
            return (0, 0);
        }
        // Headphones are unplugged (`sense = 0`), so prefer internal speaker (`Reg 4`) when
        // unmuted; fall back to headphone/line-out (`Reg 2`) if only that output is enabled.
        let atten_reg = if !spk_muted {
            self.codec_regs[4]
        } else {
            self.codec_regs[2]
        };
        let left_atten = ((atten_reg >> 6) & 0x0F) as usize;
        let right_atten = (atten_reg & 0x0F) as usize;
        (ATTEN_Q15[left_atten], ATTEN_Q15[right_atten])
    }

    /// Reads a register inside `0x14000..=0x14FFF` (`rel = offset - 0x14000`).
    pub fn read(&mut self, rel: u64, size: AccessSize) -> BusResult<u64> {
        let reg_base = rel & !0x0F;
        let word = match reg_base {
            reg::SOUND_CTRL => self.sound_ctrl,
            reg::CODEC_CTRL => self.codec_ctrl & !(1 << 24), // BUSY always clear
            reg::CODEC_STATUS => {
                if (self.codec_regs[7] & 1) != 0 {
                    let reg_idx = ((self.codec_regs[7] >> 1) & 0x07) as usize;
                    // Return requested 12-bit shadow register in bits 15:4 with VALID (bit 22) set
                    // while Reg 7 bit 0 (readback enable) remains asserted.
                    (1 << 22) | (u32::from(self.codec_regs[reg_idx] & 0x0FFF) << 4)
                } else {
                    CODEC_STATUS_IDENTITY
                }
            }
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

    /// Writes a register inside `0x14000..=0x14FFF` (`rel = offset - 0x14000`).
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
                        TraceKind::Text(format!(
                            "Screamer SOUND_CTRL <- {:#010X}",
                            self.sound_ctrl
                        )),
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
                            TraceKind::Text(format!("Screamer sample rate: {rate} Hz")),
                        );
                    }
                }
            }
            reg::CODEC_CTRL => {
                self.codec_ctrl = (self.codec_ctrl & !mask) | shifted;
                // Only subframe 0 targets the primary Screamer codec.
                if ((self.codec_ctrl >> 22) & 0x03) == 0 {
                    let addr = ((self.codec_ctrl >> 12) & 0x07) as usize;
                    let mut data = (self.codec_ctrl & 0x0FFF) as u16;
                    if addr == 1 {
                        // Recalibration completes immediately; do not keep RECALIBRATE latched.
                        data &= !codec_reg1::RECALIBRATE;
                    }
                    self.codec_regs[addr] = data;
                    if self
                        .trace
                        .is_enabled(TraceSubsystem::AUDIO, TraceLevel::Debug)
                    {
                        self.trace.record(
                            self.now,
                            None,
                            TraceSubsystem::AUDIO,
                            TraceLevel::Debug,
                            TraceKind::Text(format!("Screamer codec reg{addr} <- {data:#05X}")),
                        );
                    }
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
    /// `AUDIO_OUT` (Ch 8) step.
    ///
    /// `heathrow_bar0_base` is the physical PCI base of the enclosing Heathrow MMIO window so
    /// `LOAD_QUAD`/`STORE_QUAD` descriptors targeting Heathrow/Screamer registers (such as
    /// `FRAME_COUNT` at `+0x14050`) resolve cleanly.
    pub fn playback_target(
        &mut self,
        budget_bytes: usize,
        heathrow_bar0_base: u32,
    ) -> ScreamerPlaybackTarget<'_> {
        ScreamerPlaybackTarget {
            audio: self,
            heathrow_bar0_base,
            remaining_bytes: budget_bytes,
            pcm_buf: Vec::with_capacity(AUDIO_CHUNK_FRAMES * 2),
            deferred_mmio_writes: Vec::new(),
        }
    }

    /// Creates a paced capture [`DbdmaTarget`] adapter capped at `budget_bytes` for one
    /// `AUDIO_IN` (Ch 9) step, supplying PCM silence.
    pub fn capture_target(
        &mut self,
        budget_bytes: usize,
        heathrow_bar0_base: u32,
    ) -> ScreamerCaptureTarget<'_> {
        ScreamerCaptureTarget {
            audio: self,
            heathrow_bar0_base,
            remaining_bytes: budget_bytes,
            deferred_mmio_writes: Vec::new(),
        }
    }

    /// Clears residual carry bytes when `AUDIO_OUT` stops.
    pub fn flush_playback_carry(&mut self) {
        self.out_carry_len = 0;
    }

    fn decode_pcm_bytes(&mut self, bytes: &[u8], out: &mut Vec<i16>) {
        if !self.sink.is_connected() {
            // Track alignment carry and frame counter even when headless.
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

        let (gain_l, gain_r) = self.effective_output_gain_q15();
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
            let l = ((i32::from(raw_l) * gain_l) >> 15)
                .clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
            let r = ((i32::from(raw_r) * gain_r) >> 15)
                .clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
            out.push(l);
            out.push(r);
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

/// Paced playback [`DbdmaTarget`] for Heathrow `AUDIO_OUT` (Ch 8).
pub struct ScreamerPlaybackTarget<'a> {
    audio: &'a mut ScreamerAudio,
    heathrow_bar0_base: u32,
    remaining_bytes: usize,
    pcm_buf: Vec<i16>,
    deferred_mmio_writes: Vec<(u64, AccessSize, u32)>,
}

impl ScreamerPlaybackTarget<'_> {
    /// Submits any decoded stereo samples from this DMA burst to the attached [`AudioSink`] and
    /// returns any Heathrow `BAR0`-relative `STORE_QUAD` writes targeting registers outside
    /// Screamer (such as sibling `DBDMA` channel control registers).
    pub fn finish(self) -> Vec<(u64, AccessSize, u32)> {
        if !self.pcm_buf.is_empty() && self.audio.sink.is_connected() {
            let rate = self.audio.sample_rate_hz();
            self.audio.sink.push_samples(rate, &self.pcm_buf);
        }
        self.deferred_mmio_writes
    }
}

fn screamer_reg_read(
    audio: &mut ScreamerAudio,
    heathrow_bar0_base: u32,
    addr: u32,
    size: AccessSize,
) -> Option<u32> {
    const HEATHROW_WINDOW: u32 = 0x0008_0000;
    const AUDIO_OFFSET: u32 = 0x0001_4000;
    const AUDIO_LEN: u32 = 0x0000_1000;
    let rel = addr.checked_sub(heathrow_bar0_base)?;
    if rel >= HEATHROW_WINDOW {
        return None;
    }
    if (AUDIO_OFFSET..AUDIO_OFFSET + AUDIO_LEN).contains(&rel) {
        audio
            .read(u64::from(rel - AUDIO_OFFSET), size)
            .ok()
            .map(|v| v as u32)
    } else {
        Some(0)
    }
}

fn screamer_reg_write(
    audio: &mut ScreamerAudio,
    heathrow_bar0_base: u32,
    deferred_mmio_writes: &mut Vec<(u64, AccessSize, u32)>,
    addr: u32,
    size: AccessSize,
    value: u32,
) -> bool {
    const HEATHROW_WINDOW: u32 = 0x0008_0000;
    const AUDIO_OFFSET: u32 = 0x0001_4000;
    const AUDIO_LEN: u32 = 0x0000_1000;
    let Some(rel) = addr.checked_sub(heathrow_bar0_base) else {
        return false;
    };
    if rel >= HEATHROW_WINDOW {
        return false;
    }
    if (AUDIO_OFFSET..AUDIO_OFFSET + AUDIO_LEN).contains(&rel) {
        audio
            .write(u64::from(rel - AUDIO_OFFSET), size, u64::from(value))
            .is_ok()
    } else {
        deferred_mmio_writes.push((u64::from(rel), size, value));
        true
    }
}

impl DbdmaTarget for ScreamerPlaybackTarget<'_> {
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
        self.audio.decode_pcm_bytes(&buf[..take], &mut self.pcm_buf);
        self.remaining_bytes -= take;
        DbdmaStreamResult::Progress {
            transferred: take,
            end_of_record: false,
        }
    }

    fn reg_read(&mut self, addr: u32, size: AccessSize) -> Option<u32> {
        screamer_reg_read(self.audio, self.heathrow_bar0_base, addr, size)
    }

    fn reg_write(&mut self, addr: u32, size: AccessSize, value: u32) -> bool {
        screamer_reg_write(
            self.audio,
            self.heathrow_bar0_base,
            &mut self.deferred_mmio_writes,
            addr,
            size,
            value,
        )
    }
}

/// Paced silence capture [`DbdmaTarget`] for Heathrow `AUDIO_IN` (Ch 9).
pub struct ScreamerCaptureTarget<'a> {
    audio: &'a mut ScreamerAudio,
    heathrow_bar0_base: u32,
    remaining_bytes: usize,
    deferred_mmio_writes: Vec<(u64, AccessSize, u32)>,
}

impl ScreamerCaptureTarget<'_> {
    /// Returns any Heathrow `BAR0`-relative `STORE_QUAD` writes targeting registers outside
    /// Screamer (such as Ch 9 atomically starting Ch 8 `AUDIO_OUT` via `CHANNEL_CONTROL`).
    pub fn finish(self) -> Vec<(u64, AccessSize, u32)> {
        self.deferred_mmio_writes
    }
}

impl DbdmaTarget for ScreamerCaptureTarget<'_> {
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
        screamer_reg_read(self.audio, self.heathrow_bar0_base, addr, size)
    }

    fn reg_write(&mut self, addr: u32, size: AccessSize, value: u32) -> bool {
        screamer_reg_write(
            self.audio,
            self.heathrow_bar0_base,
            &mut self.deferred_mmio_writes,
            addr,
            size,
            value,
        )
    }
}

impl Snapshotable for ScreamerAudio {
    fn snapshot_id(&self) -> &'static str {
        "audio.screamer"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u32(self.sound_ctrl)?;
        writer.write_u32(self.codec_ctrl)?;
        for reg_val in self.codec_regs {
            writer.write_u16(reg_val)?;
        }
        writer.write_u32(self.clip_count)?;
        writer.write_bool(self.byte_swap)?;
        writer.write_u32(self.frame_count)?;
        writer.write_bytes(&self.out_carry[..self.out_carry_len])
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
        for slot in &mut self.codec_regs {
            *slot = reader.read_u16()?;
        }
        self.clip_count = reader.read_u32()?;
        self.byte_swap = reader.read_bool()?;
        self.frame_count = reader.read_u32()?;
        let carry = reader.read_bytes()?;
        if carry.len() > 3 {
            return Err(SnapshotError::CorruptData("screamer carry exceeds 3 bytes"));
        }
        self.out_carry = [0; 4];
        self.out_carry[..carry.len()].copy_from_slice(&carry);
        self.out_carry_len = carry.len();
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
    use std::sync::Mutex;

    use super::*;
    use crate::irq::heathrow::{HeathrowIrq, line};

    #[derive(Default)]
    struct CaptureAudio {
        chunks: Mutex<Vec<(u32, Vec<i16>)>>,
    }

    impl AudioSink for CaptureAudio {
        fn push_samples(&self, sample_rate_hz: u32, interleaved_stereo: &[i16]) {
            self.chunks
                .lock()
                .unwrap()
                .push((sample_rate_hz, interleaved_stereo.to_vec()));
        }
    }

    #[test]
    fn screamer_registers_sample_rates_attenuation_byte_swap_and_mute_work() {
        let irq = Arc::new(HeathrowIrq::new());
        let sink = Arc::new(CaptureAudio::default());
        let mut audio = ScreamerAudio::new(Some(irq), line::AUDIO, Some(sink.clone()));

        // Identity reports VALID | Screamer Rev 3 | Crystal manufacturer.
        assert_eq!(
            audio.read(reg::CODEC_STATUS, AccessSize::U32).unwrap(),
            u64::from(CODEC_STATUS_IDENTITY)
        );
        assert_eq!(audio.sample_rate_hz(), 44_100);

        // Program 22.05 kHz (rate code 2 << 8).
        audio
            .write(reg::SOUND_CTRL, AccessSize::U32, 2 << 8)
            .unwrap();
        assert_eq!(audio.sample_rate_hz(), 22_050);

        // Big-endian stereo frame: L = 0x4000 (16384), R = -0x2000 (-8192) at 0 dB gain.
        let mut be_bytes = Vec::new();
        be_bytes.extend_from_slice(&16_384i16.to_be_bytes());
        be_bytes.extend_from_slice(&(-8_192i16).to_be_bytes());
        {
            let mut tgt = audio.playback_target(AUDIO_CHUNK_BYTES, 0xF300_0000);
            assert_eq!(
                tgt.dma_write(0, &be_bytes, true),
                DbdmaStreamResult::Progress {
                    transferred: 4,
                    end_of_record: false
                }
            );
            tgt.finish();
        }
        assert_eq!(audio.read(reg::FRAME_COUNT, AccessSize::U32).unwrap(), 1);
        {
            let chunks = sink.chunks.lock().unwrap();
            assert_eq!(chunks.len(), 1);
            assert_eq!(chunks[0].0, 22_050);
            assert_eq!(chunks[0].1, vec![16_384, -8_192]);
        }

        // Enable BYTE_SWAP (little-endian PCM) and set speaker attenuation L=4 (~-6 dB), R=0 (0 dB).
        audio.write(reg::BYTE_SWAP, AccessSize::U32, 1).unwrap();
        audio
            .write(reg::CODEC_CTRL, AccessSize::U32, (4 << 12) | (4 << 6))
            .unwrap();
        // Reg 7 readback returns the selected 12-bit shadow register while bit 0 is set.
        audio
            .write(reg::CODEC_CTRL, AccessSize::U32, (7 << 12) | (4 << 1) | 1)
            .unwrap();
        assert_eq!(
            audio.read(reg::CODEC_STATUS, AccessSize::U32).unwrap(),
            u64::from((1u32 << 22) | (u32::from(4u16 << 6) << 4))
        );
        audio
            .write(reg::CODEC_CTRL, AccessSize::U32, 7 << 12)
            .unwrap();
        assert_eq!(
            audio.read(reg::CODEC_STATUS, AccessSize::U32).unwrap(),
            u64::from(CODEC_STATUS_IDENTITY)
        );
        let mut le_bytes = Vec::new();
        le_bytes.extend_from_slice(&16_384i16.to_le_bytes());
        le_bytes.extend_from_slice(&8_192i16.to_le_bytes());
        {
            let mut tgt = audio.playback_target(AUDIO_CHUNK_BYTES, 0xF300_0000);
            let _ = tgt.dma_write(0, &le_bytes, true);
            assert_eq!(tgt.reg_read(0xF301_4050, AccessSize::U32), Some(2));
            tgt.finish();
        }
        {
            let chunks = sink.chunks.lock().unwrap();
            assert_eq!(chunks.len(), 2);
            // L attenuated by ATTEN_Q15[4] (16423 / 32768 ≈ 0.5012), R unchanged.
            assert_eq!(chunks[1].1[0], ((16_384i32 * ATTEN_Q15[4]) >> 15) as i16);
            assert_eq!(chunks[1].1[1], 8_192);
        }

        // Mute both speaker (bit 7) and headphone (bit 9) in Reg 1 -> silence.
        audio
            .write(
                reg::CODEC_CTRL,
                AccessSize::U32,
                (1 << 12) | u64::from(codec_reg1::MUTE_SPEAKER | codec_reg1::MUTE_HEADPHONE),
            )
            .unwrap();
        {
            let mut tgt = audio.playback_target(AUDIO_CHUNK_BYTES, 0xF300_0000);
            let _ = tgt.dma_write(0, &le_bytes, true);
            tgt.finish();
        }
        let chunks = sink.chunks.lock().unwrap();
        assert_eq!(chunks[2].1, vec![0, 0]);
    }
}
