//! Host display sink abstraction and concrete video controllers.
//!
//! Display controllers rasterize scanout frames into [`FrameBuffer`] (`RGBA8888`) and submit them
//! through [`DisplaySink`] without depending on any windowing or GPU crate.

pub mod ati_rage_pro;
pub mod monitor;

/// Tightly packed `RGBA8888` display frame produced by a video controller.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FrameBuffer {
    pub width: u32,
    pub height: u32,
    /// Row-major `RGBA8888` pixel bytes (`width * height * 4` bytes).
    pub pixels: Vec<u8>,
}

impl FrameBuffer {
    pub fn new(width: u32, height: u32) -> Self {
        let len = (width as usize)
            .saturating_mul(height as usize)
            .saturating_mul(4);
        Self {
            width,
            height,
            pixels: vec![0; len],
        }
    }

    pub fn resize(&mut self, width: u32, height: u32) {
        let len = (width as usize)
            .saturating_mul(height as usize)
            .saturating_mul(4);
        self.width = width;
        self.height = height;
        if self.pixels.len() != len {
            self.pixels.resize(len, 0);
        }
    }
}

/// Host-side consumer for rasterized video frames.
///
/// Mirrors `SerialBackend`: hardware devices call [`DisplaySink::is_connected`] before performing
/// scanout conversion so headless runs using [`NullDisplay`] incur zero pixel-conversion overhead.
pub trait DisplaySink: Send + Sync {
    /// Returns `true` when an active viewer is attached and requires rasterized frames.
    fn is_connected(&self) -> bool {
        true
    }

    /// Receives a freshly rasterized frame at `VBlank`.
    fn present(&self, frame: &FrameBuffer);
}

/// Unconnected display sink used for headless operation and tests.
#[derive(Debug, Default, Clone, Copy)]
pub struct NullDisplay;

impl DisplaySink for NullDisplay {
    fn is_connected(&self) -> bool {
        false
    }

    fn present(&self, _frame: &FrameBuffer) {}
}
