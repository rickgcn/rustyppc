//! Host audio sink abstraction and concrete sound controllers.
//!
//! Audio controllers decode guest PCM streams into interleaved stereo `i16` samples and submit
//! them through [`AudioSink`] without depending on any host audio backend crate.

pub mod davbus;
pub mod screamer;

/// Host-side consumer for interleaved stereo `i16` PCM audio emitted by a sound controller.
///
/// Mirrors [`crate::video::DisplaySink`]: hardware devices check [`AudioSink::is_connected`]
/// before mixing or copying PCM samples so headless runs using [`NullAudio`] incur zero audio
/// processing overhead while preserving guest DMA timing and interrupts.
pub trait AudioSink: Send + Sync {
    /// Returns `true` when an active host consumer is attached and accepting audio samples.
    fn is_connected(&self) -> bool {
        true
    }

    /// Receives interleaved stereo `[L0, R0, L1, R1, ...]` 16-bit signed PCM samples at
    /// `sample_rate_hz`.
    fn push_samples(&self, sample_rate_hz: u32, interleaved_stereo: &[i16]);

    /// Clears any buffered audio (invoked on hard reset).
    fn clear(&self) {}
}

/// Unconnected audio sink used for headless operation and tests.
#[derive(Debug, Default, Clone, Copy)]
pub struct NullAudio;

impl AudioSink for NullAudio {
    fn is_connected(&self) -> bool {
        false
    }

    fn push_samples(&self, _sample_rate_hz: u32, _interleaved_stereo: &[i16]) {}
}
