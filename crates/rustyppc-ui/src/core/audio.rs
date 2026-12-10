//! Multi-VM host audio output mixer backed by `cpal`.
//!
//! Lazily opens the host default output stream when the first VM attaches an [`AudioConsumer`]
//! and mixes all concurrently active VMs into a single shared output stream with saturation
//! clamping. When no host audio output device is available (for example in headless sessions),
//! the mixer degrades gracefully to silent operation without blocking VM startup.

use std::sync::{Arc, Mutex};

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{SampleFormat, Stream, StreamConfig};
use rustyppc_vmm::audio::AudioConsumer;

struct SourceEntry {
    slug: String,
    consumer: AudioConsumer,
}

/// Shared host audio output mixer combining all active VMs into one `cpal` playback stream.
pub struct AudioMixer {
    sources: Arc<Mutex<Vec<SourceEntry>>>,
    stream: Option<Stream>,
    stream_failed: bool,
}

impl Default for AudioMixer {
    fn default() -> Self {
        Self::new()
    }
}

impl AudioMixer {
    pub fn new() -> Self {
        Self {
            sources: Arc::new(Mutex::new(Vec::new())),
            stream: None,
            stream_failed: false,
        }
    }

    /// Attaches (or replaces) the [`AudioConsumer`] for VM `slug` and ensures host playback is
    /// running if a host output device is available.
    pub fn attach(&mut self, slug: String, consumer: AudioConsumer) {
        {
            let mut guard = self.sources.lock().unwrap();
            guard.retain(|entry| entry.slug != slug);
            guard.push(SourceEntry { slug, consumer });
        }
        if self.stream.is_none() && !self.stream_failed {
            match open_output_stream(Arc::clone(&self.sources)) {
                Some(stream) => self.stream = Some(stream),
                None => self.stream_failed = true,
            }
        }
    }

    /// Detaches VM `slug` from the host mixer and closes the host stream once no VMs remain.
    pub fn detach(&mut self, slug: &str) {
        let is_empty = {
            let mut guard = self.sources.lock().unwrap();
            guard.retain(|entry| entry.slug != slug);
            guard.is_empty()
        };
        if is_empty {
            self.stream = None;
            self.stream_failed = false;
        }
    }

    /// Detaches all VMs and releases the host audio output stream.
    pub fn clear(&mut self) {
        self.sources.lock().unwrap().clear();
        self.stream = None;
        self.stream_failed = false;
    }
}

fn mix_into_scratch(
    sources: &[SourceEntry],
    scratch: &mut Vec<f32>,
    len: usize,
    sample_rate: u32,
    channels: usize,
) {
    if scratch.len() < len {
        scratch.resize(len, 0.0);
    }
    let slice = &mut scratch[..len];
    slice.fill(0.0);
    for entry in sources {
        entry.consumer.mix_into_f32(slice, sample_rate, channels);
    }
    for sample in slice.iter_mut() {
        *sample = sample.clamp(-1.0, 1.0);
    }
}

fn open_output_stream(sources: Arc<Mutex<Vec<SourceEntry>>>) -> Option<Stream> {
    let host = cpal::default_host();
    let device = host.default_output_device()?;
    let supported = device.default_output_config().ok()?;
    let sample_format = supported.sample_format();
    let config: StreamConfig = supported.into();
    let sample_rate = config.sample_rate;
    let channels = usize::from(config.channels);
    if sample_rate == 0 || channels == 0 {
        return None;
    }

    let err_fn = |_err| {};
    let stream = match sample_format {
        SampleFormat::F32 => {
            let mut scratch = Vec::with_capacity(2048);
            device
                .build_output_stream(
                    config,
                    move |data: &mut [f32], _| {
                        let guard = sources.lock().unwrap();
                        mix_into_scratch(&guard, &mut scratch, data.len(), sample_rate, channels);
                        data.copy_from_slice(&scratch[..data.len()]);
                    },
                    err_fn,
                    None,
                )
                .ok()?
        }
        SampleFormat::I16 => {
            let mut scratch = Vec::with_capacity(2048);
            device
                .build_output_stream(
                    config,
                    move |data: &mut [i16], _| {
                        let len = data.len();
                        let guard = sources.lock().unwrap();
                        mix_into_scratch(&guard, &mut scratch, len, sample_rate, channels);
                        for (dst, &src) in data.iter_mut().zip(&scratch[..len]) {
                            *dst = (src * 32_767.0).round() as i16;
                        }
                    },
                    err_fn,
                    None,
                )
                .ok()?
        }
        SampleFormat::U16 => {
            let mut scratch = Vec::with_capacity(2048);
            device
                .build_output_stream(
                    config,
                    move |data: &mut [u16], _| {
                        let len = data.len();
                        let guard = sources.lock().unwrap();
                        mix_into_scratch(&guard, &mut scratch, len, sample_rate, channels);
                        for (dst, &src) in data.iter_mut().zip(&scratch[..len]) {
                            *dst = ((src * 0.5 + 0.5) * 65_535.0).round() as u16;
                        }
                    },
                    err_fn,
                    None,
                )
                .ok()?
        }
        _ => return None,
    };

    stream.play().ok()?;
    Some(stream)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustyppc_devices::audio::AudioSink;
    use rustyppc_vmm::audio::AudioChannel;

    #[test]
    fn mix_sources_sums_multiple_vms_and_clamps_output() {
        let vm1 = AudioChannel::new();
        let vm2 = AudioChannel::new();
        let sources = vec![
            SourceEntry {
                slug: "vm1".to_owned(),
                consumer: vm1.attach_consumer(),
            },
            SourceEntry {
                slug: "vm2".to_owned(),
                consumer: vm2.attach_consumer(),
            },
        ];

        // VM1 pushes +0.75 L / -0.5 R; VM2 pushes +0.75 L / -0.75 R -> L saturates at +1.0, R at -1.0.
        let s1 = [24_576i16, -16_384i16].repeat(512);
        let s2 = [24_576i16, -24_576i16].repeat(512);
        vm1.push_samples(44_100, &s1);
        vm2.push_samples(44_100, &s2);

        let mut scratch = Vec::new();
        mix_into_scratch(&sources, &mut scratch, 16 * 2, 44_100, 2);
        // Steady-state frame (after 7-tap FIR warm-up): L saturated to +1.0, R saturated to -1.0.
        assert!((scratch[20] - 1.0).abs() < 1e-4, "L={}", scratch[20]);
        assert!((scratch[21] + 1.0).abs() < 1e-4, "R={}", scratch[21]);
    }
}
