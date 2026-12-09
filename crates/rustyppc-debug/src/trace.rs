//! Per-VM structured hardware trace ring buffer with subsystem and level filtering.
//!
//! High-frequency events (instruction steps, MMIO accesses, exceptions, IRQs, DMA)
//! are encoded as allocation-free [`TraceKind`] variants so tracing can remain enabled
//! during firmware and OS bring-up without per-event heap churn.

use std::collections::VecDeque;
use std::fmt::{self, Write as _};
use std::ops::{BitAnd, BitOr, BitOrAssign};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use rustyppc_core::addr::PhysAddr;
use rustyppc_core::endian::AccessSize;
use rustyppc_core::irq::{CpuId, IrqId};
use rustyppc_core::time::VirtTime;

type NotifyCallback = Arc<dyn Fn() + Send + Sync>;

/// Subsystem bitmask used to filter and tag [`TraceEvent`] records.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct TraceSubsystem(u32);

impl TraceSubsystem {
    pub const NONE: Self = Self(0);
    pub const CPU: Self = Self(1 << 0);
    pub const MMU: Self = Self(1 << 1);
    pub const EXC: Self = Self(1 << 2);
    pub const BRIDGE: Self = Self(1 << 3);
    pub const PCI: Self = Self(1 << 4);
    pub const MACIO: Self = Self(1 << 5);
    pub const DBDMA: Self = Self(1 << 6);
    pub const PMU: Self = Self(1 << 7);
    pub const SERIAL: Self = Self(1 << 8);
    pub const STORAGE: Self = Self(1 << 9);
    pub const VIDEO: Self = Self(1 << 10);
    pub const AUDIO: Self = Self(1 << 11);
    pub const NET: Self = Self(1 << 12);
    pub const IRQ: Self = Self(1 << 13);
    pub const MACHINE: Self = Self(1 << 14);
    pub const VMM: Self = Self(1 << 15);
    pub const ALL: Self = Self(0x0000_FFFF);

    pub const fn from_bits(bits: u32) -> Self {
        Self(bits & Self::ALL.0)
    }

    pub const fn bits(self) -> u32 {
        self.0
    }

    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    pub const fn intersects(self, other: Self) -> bool {
        (self.0 & other.0) != 0
    }

    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    pub const fn without(self, other: Self) -> Self {
        Self(self.0 & !other.0)
    }
}

impl BitOr for TraceSubsystem {
    type Output = Self;

    fn bitor(self, rhs: Self) -> Self {
        self.union(rhs)
    }
}

impl BitOrAssign for TraceSubsystem {
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

impl BitAnd for TraceSubsystem {
    type Output = Self;

    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

const SUBSYSTEM_NAMES: [(TraceSubsystem, &str); 16] = [
    (TraceSubsystem::CPU, "cpu"),
    (TraceSubsystem::MMU, "mmu"),
    (TraceSubsystem::EXC, "exc"),
    (TraceSubsystem::BRIDGE, "bridge"),
    (TraceSubsystem::PCI, "pci"),
    (TraceSubsystem::MACIO, "macio"),
    (TraceSubsystem::DBDMA, "dbdma"),
    (TraceSubsystem::PMU, "pmu"),
    (TraceSubsystem::SERIAL, "serial"),
    (TraceSubsystem::STORAGE, "storage"),
    (TraceSubsystem::VIDEO, "video"),
    (TraceSubsystem::AUDIO, "audio"),
    (TraceSubsystem::NET, "net"),
    (TraceSubsystem::IRQ, "irq"),
    (TraceSubsystem::MACHINE, "machine"),
    (TraceSubsystem::VMM, "vmm"),
];

impl fmt::Display for TraceSubsystem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.0 == 0 {
            return f.write_str("none");
        }
        let mut first = true;
        for (bit, name) in SUBSYSTEM_NAMES {
            if self.intersects(bit) {
                if !first {
                    f.write_str("|")?;
                }
                f.write_str(name)?;
                first = false;
            }
        }
        Ok(())
    }
}

/// Severity threshold ordered from most critical (`Error`) to most verbose (`Trace`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum TraceLevel {
    Error = 0,
    Warn = 1,
    Info = 2,
    Debug = 3,
    Trace = 4,
}

impl fmt::Display for TraceLevel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let label = match self {
            Self::Error => "ERR",
            Self::Warn => "WRN",
            Self::Info => "INF",
            Self::Debug => "DBG",
            Self::Trace => "TRC",
        };
        f.write_str(label)
    }
}

/// Filter controlling which subsystems and verbosity levels enter a [`TraceRing`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TraceFilter {
    pub subsystems: TraceSubsystem,
    pub max_level: TraceLevel,
}

impl TraceFilter {
    pub const fn new(subsystems: TraceSubsystem, max_level: TraceLevel) -> Self {
        Self {
            subsystems,
            max_level,
        }
    }

    pub const fn none() -> Self {
        Self::new(TraceSubsystem::NONE, TraceLevel::Error)
    }

    pub const fn all(max_level: TraceLevel) -> Self {
        Self::new(TraceSubsystem::ALL, max_level)
    }

    /// Returns `true` if an event tagged with `subsystem` and `level` passes this filter.
    pub const fn allows(self, subsystem: TraceSubsystem, level: TraceLevel) -> bool {
        (level as u8) <= (self.max_level as u8) && self.subsystems.intersects(subsystem)
    }

    /// Packs `(enabled, max_level, subsystems)` into a single `u64` for lock-free hot-path checks.
    pub const fn pack(self, enabled: bool) -> u64 {
        let en = if enabled { 1u64 << 40 } else { 0 };
        let lvl = (self.max_level as u64) << 32;
        en | lvl | (self.subsystems.bits() as u64)
    }

    /// Evaluates a packed [`Self::pack`] word without unpacking structs or acquiring locks.
    #[inline]
    pub const fn packed_allows(packed: u64, subsystem: TraceSubsystem, level: TraceLevel) -> bool {
        if (packed & (1u64 << 40)) == 0 {
            return false;
        }
        let max_level = ((packed >> 32) & 0xFF) as u8;
        let mask = (packed & 0xFFFF_FFFF) as u32;
        (level as u8) <= max_level && (mask & subsystem.bits()) != 0
    }
}

impl Default for TraceFilter {
    fn default() -> Self {
        Self::all(TraceLevel::Info)
    }
}

/// Structured hardware event payload stored inside [`TraceEvent`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TraceKind {
    Insn {
        pc: u32,
        word: u32,
    },
    Mmio {
        write: bool,
        addr: PhysAddr,
        size: AccessSize,
        value: u64,
    },
    Exception {
        vector: u32,
        srr0: u32,
        srr1: u32,
        dar: u32,
        dsisr: u32,
    },
    Irq {
        irq: IrqId,
        high: bool,
    },
    Dma {
        channel: u8,
        write: bool,
        addr: PhysAddr,
        len: u32,
    },
    Text(String),
}

impl fmt::Display for TraceKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Insn { pc, word } => write!(f, "insn pc={pc:#010X} word={word:#010X}"),
            Self::Mmio {
                write,
                addr,
                size,
                value,
            } => {
                let rw = if *write { 'W' } else { 'R' };
                write!(
                    f,
                    "mmio {rw}[{}] {:#010X} = {value:#X}",
                    size.byte_len(),
                    addr.raw()
                )
            }
            Self::Exception {
                vector,
                srr0,
                srr1,
                dar,
                dsisr,
            } => write!(
                f,
                "exc vec={vector:#07X} srr0={srr0:#010X} srr1={srr1:#010X} \
                 dar={dar:#010X} dsisr={dsisr:#010X}"
            ),
            Self::Irq { irq, high } => {
                let state = if *high { "high" } else { "low" };
                write!(f, "irq #{} {state}", irq.0)
            }
            Self::Dma {
                channel,
                write,
                addr,
                len,
            } => {
                let rw = if *write { 'W' } else { 'R' };
                write!(f, "dma ch={channel} {rw} {:#010X} len={len}", addr.raw())
            }
            Self::Text(msg) => f.write_str(msg),
        }
    }
}

/// Timestamped hardware trace entry stored chronologically inside [`TraceRing`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TraceEvent {
    pub seq: u64,
    pub time: VirtTime,
    pub cpu: Option<CpuId>,
    pub subsystem: TraceSubsystem,
    pub level: TraceLevel,
    pub kind: TraceKind,
}

impl fmt::Display for TraceEvent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "#{:06} [{:>12}ns] ", self.seq, self.time.as_nanos())?;
        match self.cpu {
            Some(id) => write!(f, "cpu{} ", id.0)?,
            None => f.write_str("sys  ")?,
        }
        write!(f, "{:<3} {:<7} {}", self.level, self.subsystem, self.kind)
    }
}

/// Fixed-capacity per-VM ring buffer retaining the most recent filtered [`TraceEvent`] records.
///
/// When full, pushing a new accepted record evicts the oldest entry and increments [`Self::dropped`].
#[derive(Debug, Clone)]
pub struct TraceRing {
    entries: VecDeque<TraceEvent>,
    capacity: usize,
    next_seq: u64,
    dropped: u64,
    filter: TraceFilter,
}

impl TraceRing {
    pub fn new(capacity: usize, filter: TraceFilter) -> Self {
        Self {
            entries: VecDeque::with_capacity(capacity),
            capacity,
            next_seq: 0,
            dropped: 0,
            filter,
        }
    }

    pub fn capacity(&self) -> usize {
        self.capacity
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Number of previously accepted events evicted due to ring wrap-around.
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Total number of accepted events recorded since creation or the last [`Self::clear`].
    pub fn total_recorded(&self) -> u64 {
        self.next_seq
    }

    pub fn filter(&self) -> TraceFilter {
        self.filter
    }

    pub fn set_filter(&mut self, filter: TraceFilter) {
        self.filter = filter;
    }

    /// Fast pre-check so callers can skip constructing formatted payloads when filtered out.
    pub fn is_enabled(&self, subsystem: TraceSubsystem, level: TraceLevel) -> bool {
        self.capacity > 0 && self.filter.allows(subsystem, level)
    }

    /// Records `kind` if it passes the active filter and `capacity > 0`, returning `true` if stored.
    pub fn record(
        &mut self,
        time: VirtTime,
        cpu: Option<CpuId>,
        subsystem: TraceSubsystem,
        level: TraceLevel,
        kind: TraceKind,
    ) -> bool {
        if !self.is_enabled(subsystem, level) {
            return false;
        }
        if self.entries.len() == self.capacity {
            let _ = self.entries.pop_front();
            self.dropped = self.dropped.saturating_add(1);
        }
        let seq = self.next_seq;
        self.next_seq = self.next_seq.saturating_add(1);
        self.entries.push_back(TraceEvent {
            seq,
            time,
            cpu,
            subsystem,
            level,
            kind,
        });
        true
    }

    pub fn record_text(
        &mut self,
        time: VirtTime,
        cpu: Option<CpuId>,
        subsystem: TraceSubsystem,
        level: TraceLevel,
        msg: impl Into<String>,
    ) -> bool {
        if !self.is_enabled(subsystem, level) {
            return false;
        }
        self.record(time, cpu, subsystem, level, TraceKind::Text(msg.into()))
    }

    pub fn clear(&mut self) {
        self.entries.clear();
        self.next_seq = 0;
        self.dropped = 0;
    }

    /// Iterates over retained events from oldest to newest.
    pub fn iter(&self) -> impl Iterator<Item = &TraceEvent> {
        self.entries.iter()
    }

    /// Iterates over retained events matching an additional view `filter`.
    pub fn iter_filtered(&self, filter: TraceFilter) -> impl Iterator<Item = &TraceEvent> {
        self.entries
            .iter()
            .filter(move |ev| filter.allows(ev.subsystem, ev.level))
    }

    /// Writes a chronological text dump of retained events (with drop summary if wrapped).
    pub fn dump_to(&self, out: &mut impl fmt::Write) -> fmt::Result {
        if self.dropped > 0 {
            writeln!(
                out,
                "--- trace ring wrapped: {} older event(s) dropped ---",
                self.dropped
            )?;
        }
        for ev in &self.entries {
            writeln!(out, "{ev}")?;
        }
        Ok(())
    }

    pub fn dump_string(&self) -> String {
        let mut out = String::new();
        let _ = self.dump_to(&mut out);
        out
    }

    /// Formats only events with `seq >= from_seq`; returns `None` if `from_seq` was already evicted.
    pub fn format_from_seq(&self, from_seq: u64) -> Option<String> {
        if from_seq > self.next_seq {
            return None;
        }
        if let Some(first) = self.entries.front()
            && from_seq < first.seq
        {
            return None;
        }
        let mut out = String::new();
        for ev in &self.entries {
            if ev.seq >= from_seq {
                let _ = writeln!(out, "{ev}");
            }
        }
        Some(out)
    }
}

/// Object-safe hardware trace sink shared across CPUs, devices, boards, and the VMM.
pub trait TraceSink: Send + Sync {
    /// Fast pre-check so callers skip formatting or building payloads when filtered out.
    fn is_enabled(&self, subsystem: TraceSubsystem, level: TraceLevel) -> bool;

    /// Records a structured [`TraceKind`] event at virtual timestamp `time`.
    fn record(
        &self,
        time: VirtTime,
        cpu: Option<CpuId>,
        subsystem: TraceSubsystem,
        level: TraceLevel,
        kind: TraceKind,
    );

    /// Convenience helper for formatted text diagnostics, gated by [`Self::is_enabled`].
    fn record_text(
        &self,
        time: VirtTime,
        cpu: Option<CpuId>,
        subsystem: TraceSubsystem,
        level: TraceLevel,
        message: String,
    ) {
        if self.is_enabled(subsystem, level) {
            self.record(time, cpu, subsystem, level, TraceKind::Text(message));
        }
    }
}

/// No-op [`TraceSink`] used when tracing is not attached.
#[derive(Debug, Default, Clone, Copy)]
pub struct NullTrace;

impl TraceSink for NullTrace {
    #[inline]
    fn is_enabled(&self, _subsystem: TraceSubsystem, _level: TraceLevel) -> bool {
        false
    }

    #[inline]
    fn record(
        &self,
        _time: VirtTime,
        _cpu: Option<CpuId>,
        _subsystem: TraceSubsystem,
        _level: TraceLevel,
        _kind: TraceKind,
    ) {
    }
}

/// Incremental update returned by [`TraceChannel::read_since`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TraceDelta {
    /// No new events since `(generation, seq)`.
    Unchanged,
    /// Append-only text lines covering newly arrived events up to `next_seq`.
    Append { text: String, next_seq: u64 },
    /// Full replacement (after `clear()`, initial sync, or ring wrap-around).
    Reset {
        text: String,
        generation: u64,
        next_seq: u64,
    },
}

struct TraceShared {
    packed_filter: AtomicU64,
    seq: AtomicU64,
    generation: AtomicU64,
    ring: Mutex<TraceRing>,
    notify: Mutex<Option<NotifyCallback>>,
}

/// Thread-safe, per-VM streaming trace channel implementing [`TraceSink`].
#[derive(Clone)]
pub struct TraceChannel {
    shared: Arc<TraceShared>,
}

impl TraceChannel {
    pub fn new(capacity: usize, filter: TraceFilter) -> Self {
        let packed = filter.pack(capacity > 0);
        Self {
            shared: Arc::new(TraceShared {
                packed_filter: AtomicU64::new(packed),
                seq: AtomicU64::new(0),
                generation: AtomicU64::new(1),
                ring: Mutex::new(TraceRing::new(capacity, filter)),
                notify: Mutex::new(None),
            }),
        }
    }

    pub fn filter(&self) -> TraceFilter {
        self.shared.ring.lock().unwrap().filter()
    }

    pub fn set_filter(&self, filter: TraceFilter) {
        let mut ring = self.shared.ring.lock().unwrap();
        let enabled = ring.capacity() > 0;
        ring.set_filter(filter);
        self.shared
            .packed_filter
            .store(filter.pack(enabled), Ordering::Release);
    }

    pub fn clear(&self) {
        {
            let mut ring = self.shared.ring.lock().unwrap();
            ring.clear();
            self.shared.generation.fetch_add(1, Ordering::AcqRel);
            self.shared.seq.store(0, Ordering::Release);
        }
        self.fire_notify();
    }

    pub fn latest_seq(&self) -> u64 {
        self.shared.seq.load(Ordering::Acquire)
    }

    pub fn generation(&self) -> u64 {
        self.shared.generation.load(Ordering::Acquire)
    }

    pub fn set_notify(&self, cb: Option<NotifyCallback>) {
        *self.shared.notify.lock().unwrap() = cb;
    }

    pub fn dump_string(&self) -> String {
        self.shared.ring.lock().unwrap().dump_string()
    }

    /// Reads incremental formatted trace lines since `(last_gen, last_seq)`.
    pub fn read_since(&self, last_gen: u64, last_seq: u64) -> TraceDelta {
        let cur_gen = self.shared.generation.load(Ordering::Acquire);
        let cur_seq = self.shared.seq.load(Ordering::Acquire);
        if cur_gen == last_gen && cur_seq == last_seq {
            return TraceDelta::Unchanged;
        }
        let ring = self.shared.ring.lock().unwrap();
        let actual_gen = self.shared.generation.load(Ordering::Acquire);
        let actual_seq = ring.total_recorded();
        if actual_gen == last_gen
            && let Some(delta) = ring.format_from_seq(last_seq)
        {
            return TraceDelta::Append {
                text: delta,
                next_seq: actual_seq,
            };
        }
        TraceDelta::Reset {
            text: ring.dump_string(),
            generation: actual_gen,
            next_seq: actual_seq,
        }
    }

    fn fire_notify(&self) {
        if let Some(cb) = self.shared.notify.lock().unwrap().as_ref() {
            cb();
        }
    }
}

impl TraceSink for TraceChannel {
    #[inline]
    fn is_enabled(&self, subsystem: TraceSubsystem, level: TraceLevel) -> bool {
        let packed = self.shared.packed_filter.load(Ordering::Relaxed);
        TraceFilter::packed_allows(packed, subsystem, level)
    }

    fn record(
        &self,
        time: VirtTime,
        cpu: Option<CpuId>,
        subsystem: TraceSubsystem,
        level: TraceLevel,
        kind: TraceKind,
    ) {
        if !self.is_enabled(subsystem, level) {
            return;
        }
        let stored = {
            let mut ring = self.shared.ring.lock().unwrap();
            let ok = ring.record(time, cpu, subsystem, level, kind);
            if ok {
                self.shared
                    .seq
                    .store(ring.total_recorded(), Ordering::Release);
            }
            ok
        };
        if stored {
            self.fire_notify();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn subsystem_bitmask_ops_and_formatting() {
        let mask = TraceSubsystem::CPU | TraceSubsystem::MMU;
        assert!(mask.contains(TraceSubsystem::CPU));
        assert!(mask.intersects(TraceSubsystem::MMU));
        assert!(!mask.intersects(TraceSubsystem::PCI));
        assert_eq!(mask.to_string(), "cpu|mmu");
        assert_eq!(mask.without(TraceSubsystem::CPU), TraceSubsystem::MMU);
        assert_eq!(TraceSubsystem::NONE.to_string(), "none");
    }

    #[test]
    fn ring_filters_wraps_and_formats_chronologically() {
        let filter = TraceFilter::new(
            TraceSubsystem::CPU | TraceSubsystem::PCI | TraceSubsystem::EXC,
            TraceLevel::Debug,
        );
        let mut ring = TraceRing::new(2, filter);

        // Filtered out by verbosity (Trace > Debug) and by subsystem (AUDIO not enabled).
        assert!(!ring.record(
            VirtTime::from_nanos(10),
            Some(CpuId(0)),
            TraceSubsystem::CPU,
            TraceLevel::Trace,
            TraceKind::Insn {
                pc: 0xFFF0_0100,
                word: 0x6000_0000,
            },
        ));
        assert!(!ring.record_text(
            VirtTime::from_nanos(20),
            None,
            TraceSubsystem::AUDIO,
            TraceLevel::Error,
            "ignored",
        ));
        assert!(ring.is_empty());

        // Three accepted records into capacity-2 ring: seq 0 evicted, seq 1 and 2 retained.
        assert!(ring.record(
            VirtTime::from_nanos(100),
            Some(CpuId(0)),
            TraceSubsystem::CPU,
            TraceLevel::Debug,
            TraceKind::Insn {
                pc: 0xFFF0_0100,
                word: 0x6000_0000,
            },
        ));
        assert!(ring.record(
            VirtTime::from_nanos(200),
            None,
            TraceSubsystem::PCI,
            TraceLevel::Info,
            TraceKind::Mmio {
                write: true,
                addr: PhysAddr::from_u32(0xFEE0_0000),
                size: AccessSize::U32,
                value: 0x1234,
            },
        ));
        assert!(ring.record(
            VirtTime::from_nanos(300),
            Some(CpuId(0)),
            TraceSubsystem::EXC,
            TraceLevel::Warn,
            TraceKind::Exception {
                vector: 0x00300,
                srr0: 0x8000_3000,
                srr1: 0x0000_D030,
                dar: 0x1000_5000,
                dsisr: 0x4200_0000,
            },
        ));

        assert_eq!(ring.len(), 2);
        assert_eq!(ring.dropped(), 1);
        assert_eq!(ring.total_recorded(), 3);

        let seqs: Vec<u64> = ring.iter().map(|e| e.seq).collect();
        assert_eq!(seqs, vec![1, 2]);

        let pci_only: Vec<u64> = ring
            .iter_filtered(TraceFilter::new(TraceSubsystem::PCI, TraceLevel::Info))
            .map(|e| e.seq)
            .collect();
        assert_eq!(pci_only, vec![1]);

        let dump = ring.dump_string();
        assert!(dump.contains("1 older event(s) dropped"));
        assert!(dump.contains("mmio W[4] 0xFEE00000 = 0x1234"));
        assert!(dump.contains("exc vec=0x00300"));
    }

    #[test]
    fn zero_capacity_ring_drops_nothing_and_never_panics() {
        let mut ring = TraceRing::new(0, TraceFilter::all(TraceLevel::Trace));
        assert!(!ring.is_enabled(TraceSubsystem::CPU, TraceLevel::Error));
        assert!(!ring.record_text(
            VirtTime::ZERO,
            None,
            TraceSubsystem::CPU,
            TraceLevel::Error,
            "noop",
        ));
        assert!(ring.is_empty());
        assert_eq!(ring.dropped(), 0);
    }

    #[test]
    fn trace_channel_streams_deltas_and_notifies() {
        use std::sync::atomic::AtomicUsize;

        let ch = TraceChannel::new(4, TraceFilter::all(TraceLevel::Info));
        let hits = Arc::new(AtomicUsize::new(0));
        let hits_cb = Arc::clone(&hits);
        ch.set_notify(Some(Arc::new(move || {
            hits_cb.fetch_add(1, Ordering::AcqRel);
        })));

        ch.record_text(
            VirtTime::from_nanos(10),
            None,
            TraceSubsystem::PCI,
            TraceLevel::Info,
            "BAR0 mapped".to_owned(),
        );
        assert_eq!(hits.load(Ordering::Acquire), 1);

        let (gen1, seq1) = match ch.read_since(0, 0) {
            TraceDelta::Reset {
                text,
                generation,
                next_seq,
            } => {
                assert!(text.contains("BAR0 mapped"));
                (generation, next_seq)
            }
            other => panic!("expected Reset, got {other:?}"),
        };
        assert_eq!(ch.read_since(gen1, seq1), TraceDelta::Unchanged);

        ch.record_text(
            VirtTime::from_nanos(20),
            None,
            TraceSubsystem::VIDEO,
            TraceLevel::Info,
            "mode 640x480".to_owned(),
        );
        match ch.read_since(gen1, seq1) {
            TraceDelta::Append { text, next_seq } => {
                assert!(text.contains("mode 640x480"));
                assert!(!text.contains("BAR0 mapped"));
                assert_eq!(next_seq, seq1 + 1);
            }
            other => panic!("expected Append, got {other:?}"),
        }

        ch.clear();
        match ch.read_since(gen1, seq1 + 1) {
            TraceDelta::Reset {
                text,
                generation,
                next_seq,
            } => {
                assert!(text.is_empty());
                assert_ne!(generation, gen1);
                assert_eq!(next_seq, 0);
            }
            other => panic!("expected Reset after clear, got {other:?}"),
        }
    }
}
