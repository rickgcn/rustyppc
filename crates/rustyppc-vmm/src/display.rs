//! Lock-free double-buffered display channel bridging device [`DisplaySink`] output to frontends.
//!
//! [`DisplayChannel`] tracks active consumers via an atomic viewer count so headless VMs (zero
//! attached [`DisplayViewport`] handles) report [`DisplaySink::is_connected`] as `false`, allowing
//! video controllers to skip framebuffer rasterization completely.

use std::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use rustyppc_devices::video::{DisplaySink, FrameBuffer};

type NotifyCallback = Arc<dyn Fn() + Send + Sync>;

struct DisplayShared {
    /// Producer-only staging buffer copied outside the `front` lock before an O(1) swap.
    back: Mutex<FrameBuffer>,
    /// Consumer-readable latest completed frame.
    front: Mutex<FrameBuffer>,
    seq: AtomicU64,
    presented_frames: AtomicU64,
    width: AtomicU32,
    height: AtomicU32,
    viewers: AtomicUsize,
    notify: Mutex<Option<NotifyCallback>>,
}

/// Per-VM double-buffered [`DisplaySink`] owned by `rustyppc-vmm`.
#[derive(Clone)]
pub struct DisplayChannel {
    shared: Arc<DisplayShared>,
}

impl Default for DisplayChannel {
    fn default() -> Self {
        Self::new()
    }
}

impl DisplayChannel {
    pub fn new() -> Self {
        Self {
            shared: Arc::new(DisplayShared {
                back: Mutex::new(FrameBuffer::new(0, 0)),
                front: Mutex::new(FrameBuffer::new(0, 0)),
                seq: AtomicU64::new(0),
                presented_frames: AtomicU64::new(0),
                width: AtomicU32::new(0),
                height: AtomicU32::new(0),
                viewers: AtomicUsize::new(0),
                notify: Mutex::new(None),
            }),
        }
    }

    /// Attaches a new frontend viewer, activating GPU scanout until the returned handle drops.
    pub fn attach_viewport(&self) -> DisplayViewport {
        self.shared.viewers.fetch_add(1, Ordering::AcqRel);
        DisplayViewport {
            shared: Arc::clone(&self.shared),
        }
    }

    /// Returns the number of active [`DisplayViewport`] consumers attached to this channel.
    pub fn viewer_count(&self) -> usize {
        self.shared.viewers.load(Ordering::Acquire)
    }

    /// Returns the cumulative number of frames submitted by the guest video controller.
    pub fn presented_frames(&self) -> u64 {
        self.shared.presented_frames.load(Ordering::Acquire)
    }

    /// Returns the latest submitted display resolution `(width, height)`, or `None` before the
    /// first frame is presented.
    pub fn resolution(&self) -> Option<(u32, u32)> {
        let w = self.shared.width.load(Ordering::Acquire);
        let h = self.shared.height.load(Ordering::Acquire);
        (w > 0 && h > 0).then_some((w, h))
    }

    /// Returns the monotonic sequence number of the latest front-buffer frame (`0` before any frame).
    pub fn latest_seq(&self) -> u64 {
        self.shared.seq.load(Ordering::Acquire)
    }
}

impl DisplaySink for DisplayChannel {
    fn is_connected(&self) -> bool {
        self.shared.viewers.load(Ordering::Acquire) > 0
    }

    fn present(&self, frame: &FrameBuffer) {
        {
            let mut back = self.shared.back.lock().unwrap();
            back.resize(frame.width, frame.height);
            back.pixels.copy_from_slice(&frame.pixels);
            let mut front = self.shared.front.lock().unwrap();
            std::mem::swap(&mut *back, &mut *front);
        }
        self.shared.width.store(frame.width, Ordering::Release);
        self.shared.height.store(frame.height, Ordering::Release);
        self.shared.presented_frames.fetch_add(1, Ordering::AcqRel);
        self.shared.seq.fetch_add(1, Ordering::AcqRel);

        let cb = self.shared.notify.lock().unwrap().clone();
        if let Some(wake) = cb {
            wake();
        }
    }
}

/// RAII consumer handle for reading double-buffered frames from a VM's [`DisplayChannel`].
///
/// Dropping the last [`DisplayViewport`] automatically returns the underlying video device to
/// headless zero-overhead mode (`is_connected() == false`).
pub struct DisplayViewport {
    shared: Arc<DisplayShared>,
}

impl DisplayViewport {
    /// Lock-free check returning the monotonic sequence number of the newest available frame.
    pub fn latest_seq(&self) -> u64 {
        self.shared.seq.load(Ordering::Acquire)
    }

    /// Returns the cumulative number of frames submitted by the guest video controller.
    pub fn presented_frames(&self) -> u64 {
        self.shared.presented_frames.load(Ordering::Acquire)
    }

    /// Returns the latest active display resolution `(width, height)`, if a frame has arrived.
    pub fn resolution(&self) -> Option<(u32, u32)> {
        let w = self.shared.width.load(Ordering::Acquire);
        let h = self.shared.height.load(Ordering::Acquire);
        (w > 0 && h > 0).then_some((w, h))
    }

    /// Registers an optional host wake callback invoked whenever a new frame is swapped in.
    pub fn set_frame_notify(&self, callback: Option<Arc<dyn Fn() + Send + Sync>>) {
        *self.shared.notify.lock().unwrap() = callback;
    }

    /// Invokes `f` with a zero-copy borrow of the latest front [`FrameBuffer`] and its sequence
    /// number, returning `None` if no frame has been presented yet.
    pub fn with_latest_frame<R>(&self, f: impl FnOnce(&FrameBuffer, u64) -> R) -> Option<R> {
        let seq = self.shared.seq.load(Ordering::Acquire);
        if seq == 0 {
            return None;
        }
        let front = self.shared.front.lock().unwrap();
        let current_seq = self.shared.seq.load(Ordering::Acquire);
        Some(f(&front, current_seq))
    }

    /// Copies the latest frame into `dst` only if a newer sequence than `*last_seq` is available.
    pub fn copy_if_newer(&self, last_seq: &mut u64, dst: &mut FrameBuffer) -> bool {
        let seq = self.shared.seq.load(Ordering::Acquire);
        if seq == 0 || seq == *last_seq {
            return false;
        }
        let front = self.shared.front.lock().unwrap();
        let current_seq = self.shared.seq.load(Ordering::Acquire);
        dst.resize(front.width, front.height);
        dst.pixels.copy_from_slice(&front.pixels);
        *last_seq = current_seq;
        true
    }
}

impl Drop for DisplayViewport {
    fn drop(&mut self) {
        self.shared.viewers.fetch_sub(1, Ordering::AcqRel);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn display_channel_tracks_viewers_swaps_frames_and_fires_notify() {
        let ch = DisplayChannel::new();
        assert!(!ch.is_connected());
        assert_eq!(ch.viewer_count(), 0);
        assert_eq!(ch.resolution(), None);
        assert_eq!(ch.latest_seq(), 0);

        let notified = Arc::new(AtomicUsize::new(0));
        let notified_cb = Arc::clone(&notified);

        {
            let vp = ch.attach_viewport();
            assert!(ch.is_connected());
            assert_eq!(ch.viewer_count(), 1);
            vp.set_frame_notify(Some(Arc::new(move || {
                notified_cb.fetch_add(1, Ordering::AcqRel);
            })));

            let mut fb = FrameBuffer::new(2, 2);
            fb.pixels.copy_from_slice(&[
                0x11, 0x22, 0x33, 0xFF, 0x44, 0x55, 0x66, 0xFF, 0x77, 0x88, 0x99, 0xFF, 0xAA, 0xBB,
                0xCC, 0xFF,
            ]);
            ch.present(&fb);

            assert_eq!(vp.latest_seq(), 1);
            assert_eq!(vp.presented_frames(), 1);
            assert_eq!(vp.resolution(), Some((2, 2)));
            assert_eq!(notified.load(Ordering::Acquire), 1);

            let mut seen_seq = 0;
            let mut copy = FrameBuffer::new(0, 0);
            assert!(vp.copy_if_newer(&mut seen_seq, &mut copy));
            assert_eq!(seen_seq, 1);
            assert_eq!(copy, fb);
            assert!(!vp.copy_if_newer(&mut seen_seq, &mut copy));

            let px0 = vp
                .with_latest_frame(|latest, seq| {
                    assert_eq!(seq, 1);
                    latest.pixels[0..4].to_vec()
                })
                .unwrap();
            assert_eq!(px0, vec![0x11, 0x22, 0x33, 0xFF]);
        }

        // Dropping the last viewport returns the channel to zero-overhead headless state.
        assert!(!ch.is_connected());
        assert_eq!(ch.viewer_count(), 0);
    }
}
