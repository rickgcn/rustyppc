//! Bounded stereo PCM audio ring channel bridging device [`AudioSink`] output to frontends.
//!
//! [`AudioChannel`] tracks active consumers via an atomic reference count so headless VMs (zero
//! attached [`AudioConsumer`] handles) report [`AudioSink::is_connected`] as `false`, allowing
//! sound controllers to skip PCM mixing while preserving exact virtual-time DMA pacing.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use rustyppc_devices::audio::AudioSink;

/// Stereo frame capacity of the bounded ring buffer (`8192` frames ≈ `185 ms` at `44.1 kHz`).
const RING_CAPACITY_FRAMES: usize = 8192;
/// Click-free linear fade-out length on underrun or end of stream (`32` host output frames).
const FADE_OUT_FRAMES: u32 = 32;

struct AudioRing {
    frames: Vec<[i16; 2]>,
    head: usize,
    len: usize,
    sample_rate_hz: u32,
    /// Fractional source frame phase in `[0.0, 1.0)` for linear resampling.
    phase: f64,
    /// Last consumed stereo frame for smooth interpolation and click-free fade-out.
    prev_frame: [i16; 2],
    /// True while actively draining frames from the ring.
    playing: bool,
    /// Remaining host frames of smooth linear fade-out after an underrun.
    fade_remaining: u32,
    /// 6-frame history for the 7-tap half-band DAC reconstruction filter (`[-1, 0, 9, 16, 9, 0, -1] / 32`).
    ///
    /// Nulls Nyquist (`f_s / 2`) zero-stuffing images (such as 22.05 kHz ROM audio zero-stuffed to
    /// 44.1 kHz) just as a real hardware DAC low-pass reconstruction filter does.
    fir_hist: [[i16; 2]; 6],
}

impl AudioRing {
    fn new() -> Self {
        Self {
            frames: vec![[0, 0]; RING_CAPACITY_FRAMES],
            head: 0,
            len: 0,
            sample_rate_hz: 44_100,
            phase: 0.0,
            prev_frame: [0, 0],
            playing: false,
            fade_remaining: 0,
            fir_hist: [[0, 0]; 6],
        }
    }

    fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
        self.phase = 0.0;
        self.prev_frame = [0, 0];
        self.playing = false;
        self.fade_remaining = 0;
        self.fir_hist = [[0, 0]; 6];
    }

    #[inline]
    fn filter_frame(&mut self, frame: [i16; 2]) -> [i16; 2] {
        let h = &self.fir_hist;
        let l = ((-i32::from(h[0][0])
            + 9 * i32::from(h[2][0])
            + 16 * i32::from(h[3][0])
            + 9 * i32::from(h[4][0])
            - i32::from(frame[0]))
            >> 5)
            .clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
        let r = ((-i32::from(h[0][1])
            + 9 * i32::from(h[2][1])
            + 16 * i32::from(h[3][1])
            + 9 * i32::from(h[4][1])
            - i32::from(frame[1]))
            >> 5)
            .clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16;
        self.fir_hist.copy_within(1.., 0);
        self.fir_hist[5] = frame;
        [l, r]
    }

    fn push_frame(&mut self, frame: [i16; 2]) {
        let filtered = self.filter_frame(frame);
        if self.len == RING_CAPACITY_FRAMES {
            // Drop oldest frame so latency stays bounded when the guest runs faster than real time.
            self.frames[self.head] = filtered;
            self.head = (self.head + 1) % RING_CAPACITY_FRAMES;
        } else {
            let tail = (self.head + self.len) % RING_CAPACITY_FRAMES;
            self.frames[tail] = filtered;
            self.len += 1;
        }
    }

    #[inline]
    fn pop_frame(&mut self) -> Option<[i16; 2]> {
        if self.len == 0 {
            return None;
        }
        let frame = self.frames[self.head];
        self.head = (self.head + 1) % RING_CAPACITY_FRAMES;
        self.len -= 1;
        Some(frame)
    }

    #[inline]
    fn peek_front(&self) -> Option<[i16; 2]> {
        (self.len > 0).then(|| self.frames[self.head])
    }
}

struct AudioShared {
    ring: Mutex<AudioRing>,
    consumers: AtomicUsize,
}

/// Per-VM bounded stereo PCM [`AudioSink`] owned by `rustyppc-vmm`.
#[derive(Clone)]
pub struct AudioChannel {
    shared: Arc<AudioShared>,
}

impl Default for AudioChannel {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioChannel {
    pub fn new() -> Self {
        Self {
            shared: Arc::new(AudioShared {
                ring: Mutex::new(AudioRing::new()),
                consumers: AtomicUsize::new(0),
            }),
        }
    }

    /// Attaches a new frontend consumer, activating guest PCM submission until the handle drops.
    pub fn attach_consumer(&self) -> AudioConsumer {
        self.shared.consumers.fetch_add(1, Ordering::AcqRel);
        AudioConsumer {
            shared: Arc::clone(&self.shared),
        }
    }

    /// Returns the number of active [`AudioConsumer`] handles attached to this channel.
    pub fn consumer_count(&self) -> usize {
        self.shared.consumers.load(Ordering::Acquire)
    }

    /// Discards all buffered samples (for example when pausing or stopping the VM).
    pub fn clear(&self) {
        self.shared.ring.lock().unwrap().clear();
    }
}

impl AudioSink for AudioChannel {
    fn is_connected(&self) -> bool {
        self.shared.consumers.load(Ordering::Acquire) > 0
    }

    fn push_samples(&self, sample_rate_hz: u32, interleaved_stereo: &[i16]) {
        if sample_rate_hz == 0 || interleaved_stereo.len() < 2 {
            return;
        }
        let mut ring = self.shared.ring.lock().unwrap();
        if ring.sample_rate_hz != sample_rate_hz {
            ring.sample_rate_hz = sample_rate_hz;
            ring.phase = 0.0;
            ring.fir_hist = [[0, 0]; 6];
        }
        for pair in interleaved_stereo.as_chunks::<2>().0 {
            ring.push_frame(*pair);
        }
    }

    fn clear(&self) {
        AudioChannel::clear(self);
    }
}

/// RAII consumer handle for draining and resampling stereo audio from a VM's [`AudioChannel`].
///
/// Dropping the last [`AudioConsumer`] automatically returns the underlying sound device to
/// headless zero-overhead mode (`is_connected() == false`).
pub struct AudioConsumer {
    shared: Arc<AudioShared>,
}

impl AudioConsumer {
    /// Returns the current number of buffered guest stereo frames awaiting playback.
    pub fn buffered_frames(&self) -> usize {
        self.shared.ring.lock().unwrap().len
    }

    /// Linearly resamples buffered guest stereo audio into `dst` and **adds** it into the existing
    /// buffer contents so multiple VMs can be mixed in place without extra allocations.
    ///
    /// Supports mono (`host_channels == 1`, `(L + R) * 0.5`), stereo (`host_channels == 2`), and
    /// multichannel layouts (`host_channels > 2`, populating front-left/front-right channels).
    pub fn mix_into_f32(&self, dst: &mut [f32], host_sample_rate: u32, host_channels: usize) {
        if dst.is_empty() || host_sample_rate == 0 || host_channels == 0 {
            return;
        }

        let mut ring = self.shared.ring.lock().unwrap();
        if ring.len == 0 && !ring.playing && ring.fade_remaining == 0 {
            return;
        }

        let step = f64::from(ring.sample_rate_hz) / f64::from(host_sample_rate);
        const PCM_SCALE: f32 = 1.0 / 32_768.0;

        for out_frame in dst.chunks_exact_mut(host_channels) {
            if let Some(next) = ring.peek_front() {
                ring.fade_remaining = 0;
                ring.playing = true;
                let t = ring.phase as f32;
                let l = (f32::from(ring.prev_frame[0]) * (1.0 - t) + f32::from(next[0]) * t)
                    * PCM_SCALE;
                let r = (f32::from(ring.prev_frame[1]) * (1.0 - t) + f32::from(next[1]) * t)
                    * PCM_SCALE;

                if host_channels == 1 {
                    out_frame[0] += (l + r) * 0.5;
                } else {
                    out_frame[0] += l;
                    out_frame[1] += r;
                }

                ring.phase += step;
                while ring.phase >= 1.0 {
                    ring.phase -= 1.0;
                    if let Some(consumed) = ring.pop_frame() {
                        ring.prev_frame = consumed;
                    } else {
                        ring.phase = 0.0;
                        break;
                    }
                }
            } else {
                if ring.playing {
                    ring.playing = false;
                    ring.phase = 0.0;
                    if ring.prev_frame != [0, 0] {
                        ring.fade_remaining = FADE_OUT_FRAMES;
                    }
                }
                if ring.fade_remaining > 0 {
                    ring.fade_remaining -= 1;
                    let gain = (ring.fade_remaining as f32) / (FADE_OUT_FRAMES as f32);
                    let l = f32::from(ring.prev_frame[0]) * PCM_SCALE * gain;
                    let r = f32::from(ring.prev_frame[1]) * PCM_SCALE * gain;
                    if host_channels == 1 {
                        out_frame[0] += (l + r) * 0.5;
                    } else {
                        out_frame[0] += l;
                        out_frame[1] += r;
                    }
                    if ring.fade_remaining == 0 {
                        ring.prev_frame = [0, 0];
                    }
                } else {
                    ring.prev_frame = [0, 0];
                    break;
                }
            }
        }
    }
}

impl Drop for AudioConsumer {
    fn drop(&mut self) {
        self.shared.consumers.fetch_sub(1, Ordering::AcqRel);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn audio_channel_tracks_consumers_resamples_bounds_overflow_and_clears() {
        let ch = AudioChannel::new();
        assert!(!ch.is_connected());
        assert_eq!(ch.consumer_count(), 0);

        let c1 = ch.attach_consumer();
        let c2 = ch.attach_consumer();
        assert!(ch.is_connected());
        assert_eq!(ch.consumer_count(), 2);

        // Push 32 constant stereo frames (+16384 L, -8192 R) at 22.05 kHz and mix into 44.1 kHz.
        let mut samples = Vec::with_capacity(32 * 2);
        for _ in 0..32 {
            samples.push(16_384i16);
            samples.push(-8_192i16);
        }
        ch.push_samples(22_050, &samples);
        assert_eq!(c1.buffered_frames(), 32);

        let mut out = vec![0.0f32; 20 * 2];
        c1.mix_into_f32(&mut out, 44_100, 2);
        // After the 7-tap FIR warm-up, steady-state stereo values are +0.5 and -0.25.
        assert!((out[30] - 0.5).abs() < 1e-3, "L={}", out[30]);
        assert!((out[31] + 0.25).abs() < 1e-3, "R={}", out[31]);

        // Overflow drops oldest frames rather than growing unboundedly.
        let flood = vec![1000i16; (RING_CAPACITY_FRAMES + 512) * 2];
        ch.push_samples(44_100, &flood);
        assert_eq!(c1.buffered_frames(), RING_CAPACITY_FRAMES);

        ch.clear();
        assert_eq!(c1.buffered_frames(), 0);

        drop(c1);
        assert!(ch.is_connected());
        drop(c2);
        assert!(!ch.is_connected());
    }

    #[test]
    fn halfband_reconstruction_filter_eliminates_nyquist_zero_stuffing_carrier() {
        let ch = AudioChannel::new();
        let consumer = ch.attach_consumer();

        // Simulate zero-stuffed 22.05 kHz -> 44.1 kHz stereo PCM: [+16384, -8192] on even frames,
        // [0, 0] on every odd frame (pure DC + full-scale Nyquist carrier).
        let mut samples = Vec::with_capacity(64 * 2);
        for i in 0..64 {
            if i % 2 == 0 {
                samples.push(16_384i16);
                samples.push(-8_192i16);
            } else {
                samples.push(0);
                samples.push(0);
            }
        }
        ch.push_samples(44_100, &samples);

        let mut out = vec![0.0f32; 64 * 2];
        consumer.mix_into_f32(&mut out, 44_100, 2);
        // Steady-state frames (after 7-tap FIR warm-up) must be completely flat at half DC (+0.25 L,
        // -0.125 R) with zero alternating Nyquist ripple.
        for frame in 12..60 {
            let l = out[frame * 2];
            let r = out[frame * 2 + 1];
            assert!((l - 0.25).abs() < 1e-3, "frame {frame} L={l}");
            assert!((r + 0.125).abs() < 1e-3, "frame {frame} R={r}");
        }
    }
}
