//! Deterministic virtual-time event scheduler for per-VM device timers.
//!
//! Events are ordered strictly by `(deadline, id)` so ties at the exact same
//! [`VirtTime`] fire in FIFO scheduling order. Cancellations remove entries eagerly,
//! avoiding ghost-entry buildup across repeated timer reloads.

use std::collections::BTreeMap;

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;

/// Unique handle for a scheduled timer event, used to cancel it before firing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EventId(pub u64);

/// Opaque caller-defined tag identifying which device or timer callback an event belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct EventTag(pub u64);

/// Fired event returned by [`EventScheduler::pop_due`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DueEvent {
    pub id: EventId,
    pub deadline: VirtTime,
    pub tag: EventTag,
}

/// Per-VM deterministic virtual-time timer queue.
#[derive(Debug, Clone, Default)]
pub struct EventScheduler {
    now: VirtTime,
    next_id: u64,
    queue: BTreeMap<(VirtTime, u64), EventTag>,
    by_id: BTreeMap<u64, VirtTime>,
}

impl EventScheduler {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn now(&self) -> VirtTime {
        self.now
    }

    pub fn len(&self) -> usize {
        self.queue.len()
    }

    pub fn is_empty(&self) -> bool {
        self.queue.is_empty()
    }

    /// Advances the scheduler clock forward to `target` without moving backwards.
    pub fn advance_to(&mut self, target: VirtTime) {
        if target > self.now {
            self.now = target;
        }
    }

    /// Advances the scheduler clock by `delta_ns` nanoseconds (saturating at `u64::MAX`).
    pub fn advance_by(&mut self, delta_ns: u64) {
        self.now = self.now.saturating_add(delta_ns);
    }

    /// Schedules `tag` to fire at absolute virtual timestamp `deadline`.
    pub fn schedule_at(&mut self, deadline: VirtTime, tag: EventTag) -> EventId {
        let id = self.next_id;
        self.next_id = self.next_id.checked_add(1).expect("EventId overflow");
        self.queue.insert((deadline, id), tag);
        self.by_id.insert(id, deadline);
        EventId(id)
    }

    /// Schedules `tag` to fire `delay_ns` nanoseconds after [`Self::now`].
    pub fn schedule_after(&mut self, delay_ns: u64, tag: EventTag) -> EventId {
        self.schedule_at(self.now.saturating_add(delay_ns), tag)
    }

    /// Eagerly cancels a pending event, returning `true` if it was still queued.
    pub fn cancel(&mut self, id: EventId) -> bool {
        let Some(deadline) = self.by_id.remove(&id.0) else {
            return false;
        };
        let removed = self.queue.remove(&(deadline, id.0));
        debug_assert!(removed.is_some());
        true
    }

    /// Returns the earliest pending event deadline without modifying the queue.
    pub fn next_deadline(&self) -> Option<VirtTime> {
        self.queue.first_key_value().map(|(&(when, _), _)| when)
    }

    /// Pops and returns the earliest event with `deadline <= up_to`.
    ///
    /// Advances `now` to the popped event's deadline if it exceeds the current clock.
    pub fn pop_due(&mut self, up_to: VirtTime) -> Option<DueEvent> {
        let (&(deadline, _), _) = self.queue.first_key_value()?;
        if deadline > up_to {
            return None;
        }
        let ((deadline, id), tag) = self.queue.pop_first()?;
        let _ = self.by_id.remove(&id);
        if deadline > self.now {
            self.now = deadline;
        }
        Some(DueEvent {
            id: EventId(id),
            deadline,
            tag,
        })
    }

    pub fn clear(&mut self) {
        self.queue.clear();
        self.by_id.clear();
    }

    pub fn reset(&mut self) {
        self.now = VirtTime::ZERO;
        self.next_id = 0;
        self.clear();
    }
}

impl Snapshotable for EventScheduler {
    fn snapshot_id(&self) -> &'static str {
        "machine.scheduler"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u64(self.now.as_nanos())?;
        writer.write_u64(self.next_id)?;
        writer.write_u32(self.queue.len() as u32)?;
        for (&(deadline, id), &tag) in &self.queue {
            writer.write_u64(deadline.as_nanos())?;
            writer.write_u64(id)?;
            writer.write_u64(tag.0)?;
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
        let now = VirtTime::from_nanos(reader.read_u64()?);
        let next_id = reader.read_u64()?;
        let count = reader.read_u32()? as usize;
        let mut queue = BTreeMap::new();
        let mut by_id = BTreeMap::new();
        for _ in 0..count {
            let deadline = VirtTime::from_nanos(reader.read_u64()?);
            let id = reader.read_u64()?;
            let tag = EventTag(reader.read_u64()?);
            queue.insert((deadline, id), tag);
            by_id.insert(id, deadline);
        }
        self.now = now;
        self.next_id = next_id;
        self.queue = queue;
        self.by_id = by_id;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deterministic_fifo_ordering_and_eager_cancel() {
        let mut sched = EventScheduler::new();
        let e1 = sched.schedule_at(VirtTime::from_nanos(100), EventTag(1));
        let e2 = sched.schedule_at(VirtTime::from_nanos(50), EventTag(2));
        let e3 = sched.schedule_at(VirtTime::from_nanos(100), EventTag(3));

        assert_eq!(sched.next_deadline(), Some(VirtTime::from_nanos(50)));
        assert!(sched.cancel(e2));
        assert!(!sched.cancel(e2));
        assert_eq!(sched.next_deadline(), Some(VirtTime::from_nanos(100)));

        // Nothing due before 100ns.
        assert_eq!(sched.pop_due(VirtTime::from_nanos(99)), None);

        // Equal deadlines pop strictly in insertion order (e1 then e3).
        let first = sched.pop_due(VirtTime::from_nanos(100)).unwrap();
        assert_eq!(first.id, e1);
        assert_eq!(first.tag, EventTag(1));
        assert_eq!(sched.now(), VirtTime::from_nanos(100));

        let second = sched.pop_due(VirtTime::from_nanos(100)).unwrap();
        assert_eq!(second.id, e3);
        assert_eq!(second.tag, EventTag(3));
        assert!(sched.is_empty());
    }
}
