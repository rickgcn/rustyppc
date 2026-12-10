//! Apple `Screamer` / `AWACS` external 16-bit stereo `DAVBus` audio codec (`G3DEVNOTE §2–3`).
//!
//! Physically resides on the `Whisper` personality card and attaches to a Mac I/O
//! [`crate::audio::davbus::DavBusController`] over the 5-wire `DAVBus` serial link:
//! - Eight 12-bit shadow control registers (`0..=7`: input gain, mute/routing, headphone
//!   attenuation, internal speaker attenuation, and Screamer extended controls/readback).
//! - `CODEC_STATUS` identity (`VALID` bit 22, `Screamer Rev 3` `0x3000`, `Crystal` manufacturer
//!   `0x0100`, jack sense bits) and Reg 7 shadow readback mode.
//! - Per-channel 4-bit `-1.5 dB` attenuation and speaker/headphone mute scaling before pushing
//!   stereo PCM to [`AudioSink`].
//!
//! # Unimplemented Hardware Scope
//!
//! - **Analog playthrough and multi-subframe mixing**: Only Subframe 0 stereo PCM playback is
//!   attenuated and forwarded to [`AudioSink`]; CD-ROM / PCI analog loopthrough is not emulated.

use std::sync::Arc;

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;
use rustyppc_debug::trace::{NullTrace, TraceKind, TraceLevel, TraceSink, TraceSubsystem};

use crate::audio::davbus::DavBusCodec;
use crate::audio::{AudioSink, NullAudio};

/// `CODEC_CTRL` shadow register 1 mute and calibration bits.
mod codec_reg1 {
    pub const RECALIBRATE: u16 = 1 << 2;
    pub const MUTE_SPEAKER: u16 = 1 << 7;
    pub const MUTE_HEADPHONE: u16 = 1 << 9;
}

/// `CODEC_STATUS` constant identity: `VALID` (bit 22) | `Screamer Rev 3` (`0x3000`) |
/// `Crystal` manufacturer (`0x0100`), headphones unplugged (`sense = 0`).
pub const CODEC_STATUS_IDENTITY: u32 = 0x0040_3100;

/// Q15 linear gain table for Screamer's 4-bit attenuation steps (`0..=15`, `-1.5 dB` per step).
///
/// Computed as `round(32768 * 10^(-1.5 * step / 20))`, where `0` is unity (`0 dB`).
const ATTEN_Q15: [i32; 16] = [
    32_768, 27_571, 23_198, 19_519, 16_423, 13_818, 11_627, 9_783, 8_231, 6_926, 5_827, 4_903,
    4_125, 3_471, 2_920, 2_457,
];

/// External Apple `Screamer` / `AWACS` `DAVBus` audio codec ASIC.
pub struct ScreamerCodec {
    codec_regs: [u16; 8],
    sink: Arc<dyn AudioSink>,
    trace: Arc<dyn TraceSink>,
    scaled_scratch: Vec<i16>,
}

impl ScreamerCodec {
    pub fn new(sink: Option<Arc<dyn AudioSink>>) -> Self {
        Self {
            codec_regs: [0; 8],
            sink: sink.unwrap_or_else(|| Arc::new(NullAudio)),
            trace: Arc::new(NullTrace),
            scaled_scratch: Vec::new(),
        }
    }

    /// Returns the raw 12-bit value of shadow codec register `index` (`0..=7`), or `0` if out of
    /// range.
    pub fn reg(&self, index: usize) -> u16 {
        self.codec_regs.get(index).copied().unwrap_or(0)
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
}

impl DavBusCodec for ScreamerCodec {
    fn read_status(&self) -> u32 {
        if (self.codec_regs[7] & 1) != 0 {
            let reg_idx = ((self.codec_regs[7] >> 1) & 0x07) as usize;
            // Return requested 12-bit shadow register in bits 15:4 with VALID (bit 22) set
            // while Reg 7 bit 0 (readback enable) remains asserted.
            (1 << 22) | (u32::from(self.codec_regs[reg_idx] & 0x0FFF) << 4)
        } else {
            CODEC_STATUS_IDENTITY
        }
    }

    fn write_control(&mut self, control_word: u32, now: VirtTime) {
        // Only subframe 0 targets the primary Screamer codec.
        if ((control_word >> 22) & 0x03) != 0 {
            return;
        }
        let addr = ((control_word >> 12) & 0x07) as usize;
        let mut data = (control_word & 0x0FFF) as u16;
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
                now,
                None,
                TraceSubsystem::AUDIO,
                TraceLevel::Debug,
                TraceKind::Text(format!("Screamer codec reg{addr} <- {data:#05X}")),
            );
        }
    }

    fn is_output_connected(&self) -> bool {
        self.sink.is_connected()
    }

    fn push_stereo_pcm(&mut self, sample_rate_hz: u32, interleaved_stereo: &[i16]) {
        if !self.sink.is_connected() || interleaved_stereo.is_empty() {
            return;
        }
        let (gain_l, gain_r) = self.effective_output_gain_q15();
        self.scaled_scratch.clear();
        self.scaled_scratch.reserve(interleaved_stereo.len());
        let (frames, _) = interleaved_stereo.as_chunks::<2>();
        for &[raw_l, raw_r] in frames {
            let l = ((i32::from(raw_l) * gain_l) >> 15)
                .clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
            let r = ((i32::from(raw_r) * gain_r) >> 15)
                .clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
            self.scaled_scratch.push(l);
            self.scaled_scratch.push(r);
        }
        if !self.scaled_scratch.is_empty() {
            self.sink.push_samples(sample_rate_hz, &self.scaled_scratch);
        }
    }

    fn set_trace(&mut self, trace: Arc<dyn TraceSink>) {
        self.trace = trace;
    }

    fn reset(&mut self, hard: bool) {
        self.codec_regs = [0; 8];
        if hard {
            self.sink.clear();
        }
    }
}

impl Snapshotable for ScreamerCodec {
    fn snapshot_id(&self) -> &'static str {
        "audio.screamer"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        for reg_val in self.codec_regs {
            writer.write_u16(reg_val)?;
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
        for slot in &mut self.codec_regs {
            *slot = reader.read_u16()?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use rustyppc_core::endian::AccessSize;

    use super::*;
    use crate::audio::davbus::{AUDIO_CHUNK_BYTES, DavBusController, DavBusMmioWindow, reg};
    use crate::dma::dbdma::{DbdmaStreamResult, DbdmaTarget};
    use crate::irq::heathrow::{HeathrowIrq, line};

    const TEST_WINDOW: DavBusMmioWindow = DavBusMmioWindow {
        macio_base: 0xF300_0000,
        macio_len: 0x0008_0000,
        davbus_offset: 0x0001_4000,
        davbus_len: 0x0000_1000,
    };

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
    fn screamer_over_davbus_handles_sample_rates_attenuation_byte_swap_and_mute() {
        let irq = Arc::new(HeathrowIrq::new());
        let sink = Arc::new(CaptureAudio::default());
        let codec = Box::new(ScreamerCodec::new(Some(sink.clone())));
        let mut davbus = DavBusController::new(Some(irq), line::AUDIO, Some(codec));

        // Identity reports VALID | Screamer Rev 3 | Crystal manufacturer.
        assert_eq!(
            davbus.read(reg::CODEC_STATUS, AccessSize::U32).unwrap(),
            u64::from(CODEC_STATUS_IDENTITY)
        );
        assert_eq!(davbus.sample_rate_hz(), 44_100);

        // Program 22.05 kHz (rate code 2 << 8).
        davbus
            .write(reg::SOUND_CTRL, AccessSize::U32, 2 << 8)
            .unwrap();
        assert_eq!(davbus.sample_rate_hz(), 22_050);

        // Big-endian stereo frame: L = 0x4000 (16384), R = -0x2000 (-8192) at 0 dB gain.
        let mut be_bytes = Vec::new();
        be_bytes.extend_from_slice(&16_384i16.to_be_bytes());
        be_bytes.extend_from_slice(&(-8_192i16).to_be_bytes());
        {
            let mut tgt = davbus.playback_target(AUDIO_CHUNK_BYTES, TEST_WINDOW);
            assert_eq!(
                tgt.dma_write(0, &be_bytes, true),
                DbdmaStreamResult::Progress {
                    transferred: 4,
                    end_of_record: false
                }
            );
            tgt.finish();
        }
        assert_eq!(davbus.read(reg::FRAME_COUNT, AccessSize::U32).unwrap(), 1);
        {
            let chunks = sink.chunks.lock().unwrap();
            assert_eq!(chunks.len(), 1);
            assert_eq!(chunks[0].0, 22_050);
            assert_eq!(chunks[0].1, vec![16_384, -8_192]);
        }

        // Enable BYTE_SWAP (little-endian PCM) and set speaker attenuation L=4 (~-6 dB), R=0 (0 dB).
        davbus.write(reg::BYTE_SWAP, AccessSize::U32, 1).unwrap();
        davbus
            .write(reg::CODEC_CTRL, AccessSize::U32, (4 << 12) | (4 << 6))
            .unwrap();
        // Reg 7 readback returns the selected 12-bit shadow register while bit 0 is set.
        davbus
            .write(reg::CODEC_CTRL, AccessSize::U32, (7 << 12) | (4 << 1) | 1)
            .unwrap();
        assert_eq!(
            davbus.read(reg::CODEC_STATUS, AccessSize::U32).unwrap(),
            u64::from((1u32 << 22) | (u32::from(4u16 << 6) << 4))
        );
        davbus
            .write(reg::CODEC_CTRL, AccessSize::U32, 7 << 12)
            .unwrap();
        assert_eq!(
            davbus.read(reg::CODEC_STATUS, AccessSize::U32).unwrap(),
            u64::from(CODEC_STATUS_IDENTITY)
        );
        let mut le_bytes = Vec::new();
        le_bytes.extend_from_slice(&16_384i16.to_le_bytes());
        le_bytes.extend_from_slice(&8_192i16.to_le_bytes());
        {
            let mut tgt = davbus.playback_target(AUDIO_CHUNK_BYTES, TEST_WINDOW);
            let _ = tgt.dma_write(0, &le_bytes, true);
            assert_eq!(tgt.reg_read(0xF301_4050, AccessSize::U32), Some(2));
            tgt.finish();
        }
        {
            let chunks = sink.chunks.lock().unwrap();
            assert_eq!(chunks.len(), 2);
            assert_eq!(chunks[1].1[0], ((16_384i32 * ATTEN_Q15[4]) >> 15) as i16);
            assert_eq!(chunks[1].1[1], 8_192);
        }

        // Mute both speaker (bit 7) and headphone (bit 9) in Reg 1 -> silence.
        davbus
            .write(
                reg::CODEC_CTRL,
                AccessSize::U32,
                (1 << 12) | u64::from(codec_reg1::MUTE_SPEAKER | codec_reg1::MUTE_HEADPHONE),
            )
            .unwrap();
        {
            let mut tgt = davbus.playback_target(AUDIO_CHUNK_BYTES, TEST_WINDOW);
            let _ = tgt.dma_write(0, &le_bytes, true);
            tgt.finish();
        }
        let chunks = sink.chunks.lock().unwrap();
        assert_eq!(chunks[2].1, vec![0, 0]);
    }
}
