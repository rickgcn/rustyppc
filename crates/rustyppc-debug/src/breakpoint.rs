//! Per-VM execution breakpoint and data watchpoint tables.
//!
//! Checking breakpoints in the VMM run loop avoids patching guest ROM or RAM with
//! trap instructions, keeping read-only firmware images and instruction caches intact.

use rustyppc_core::addr::{AddrRange, EffAddr};
use rustyppc_core::irq::CpuId;

/// Access direction matched by a [`Watchpoint`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WatchKind {
    Read,
    Write,
    Access,
}

impl WatchKind {
    pub const fn matches_access(self, is_write: bool) -> bool {
        match self {
            Self::Read => !is_write,
            Self::Write => is_write,
            Self::Access => true,
        }
    }
}

/// Non-invasive execution breakpoint at effective address `addr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ExecBreakpoint {
    pub addr: EffAddr,
    /// When `None`, matches any CPU core; when `Some(id)`, matches only core `id`.
    pub cpu: Option<CpuId>,
}

/// Data memory watchpoint over `[addr, addr + len)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Watchpoint {
    pub addr: EffAddr,
    pub len: u64,
    pub kind: WatchKind,
    /// When `None`, matches any CPU core; when `Some(id)`, matches only core `id`.
    pub cpu: Option<CpuId>,
}

impl Watchpoint {
    pub fn matches(&self, cpu: CpuId, addr: EffAddr, len: u64, is_write: bool) -> bool {
        if !self.kind.matches_access(is_write) {
            return false;
        }
        if let Some(target) = self.cpu
            && target != cpu
        {
            return false;
        }
        let (Some(wp_range), Some(access_range)) = (
            AddrRange::new(self.addr.raw(), self.len),
            AddrRange::new(addr.raw(), len),
        ) else {
            return false;
        };
        wp_range.overlaps(access_range)
    }
}

/// Per-VM collection of active execution breakpoints and data watchpoints.
#[derive(Debug, Clone, Default)]
pub struct BreakpointSet {
    exec: Vec<ExecBreakpoint>,
    watch: Vec<Watchpoint>,
}

impl BreakpointSet {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.exec.is_empty() && self.watch.is_empty()
    }

    pub fn has_exec_breakpoints(&self) -> bool {
        !self.exec.is_empty()
    }

    pub fn has_watchpoints(&self) -> bool {
        !self.watch.is_empty()
    }

    pub fn exec_breakpoints(&self) -> &[ExecBreakpoint] {
        &self.exec
    }

    pub fn watchpoints(&self) -> &[Watchpoint] {
        &self.watch
    }

    pub fn clear(&mut self) {
        self.exec.clear();
        self.watch.clear();
    }

    /// Inserts an execution breakpoint if not already present, returning `true` when added.
    pub fn add_exec(&mut self, addr: EffAddr, cpu: Option<CpuId>) -> bool {
        let bp = ExecBreakpoint { addr, cpu };
        if self.exec.contains(&bp) {
            return false;
        }
        self.exec.push(bp);
        true
    }

    /// Removes the exact matching execution breakpoint, returning `true` if one was removed.
    pub fn remove_exec(&mut self, addr: EffAddr, cpu: Option<CpuId>) -> bool {
        let bp = ExecBreakpoint { addr, cpu };
        if let Some(idx) = self.exec.iter().position(|x| *x == bp) {
            self.exec.swap_remove(idx);
            true
        } else {
            false
        }
    }

    /// Returns `true` if any active execution breakpoint matches `(cpu, pc)`.
    pub fn matches_exec(&self, cpu: CpuId, pc: EffAddr) -> bool {
        self.exec
            .iter()
            .any(|bp| bp.addr == pc && bp.cpu.is_none_or(|id| id == cpu))
    }

    /// Inserts a watchpoint with valid non-empty address range, returning `true` when added.
    pub fn add_watch(&mut self, wp: Watchpoint) -> bool {
        if AddrRange::new(wp.addr.raw(), wp.len).is_none() || self.watch.contains(&wp) {
            return false;
        }
        self.watch.push(wp);
        true
    }

    /// Removes the exact matching watchpoint, returning `true` if one was removed.
    pub fn remove_watch(
        &mut self,
        addr: EffAddr,
        len: u64,
        kind: WatchKind,
        cpu: Option<CpuId>,
    ) -> bool {
        let target = Watchpoint {
            addr,
            len,
            kind,
            cpu,
        };
        if let Some(idx) = self.watch.iter().position(|x| *x == target) {
            self.watch.swap_remove(idx);
            true
        } else {
            false
        }
    }

    /// Returns the first watchpoint overlapping `[addr, addr + len)` for `(cpu, is_write)`.
    pub fn matches_watch(
        &self,
        cpu: CpuId,
        addr: EffAddr,
        len: u64,
        is_write: bool,
    ) -> Option<&Watchpoint> {
        self.watch
            .iter()
            .find(|wp| wp.matches(cpu, addr, len, is_write))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exec_breakpoints_support_global_and_per_cpu_scopes() {
        let mut set = BreakpointSet::new();
        assert!(set.is_empty());

        let rom_entry = EffAddr::from_u32(0xFFF0_0100);
        let core1_pc = EffAddr::from_u32(0x0000_2000);

        assert!(set.add_exec(rom_entry, None));
        assert!(!set.add_exec(rom_entry, None)); // deduplicated
        assert!(set.add_exec(core1_pc, Some(CpuId(1))));

        assert!(set.matches_exec(CpuId(0), rom_entry));
        assert!(set.matches_exec(CpuId(1), rom_entry));
        assert!(!set.matches_exec(CpuId(0), core1_pc));
        assert!(set.matches_exec(CpuId(1), core1_pc));

        assert!(set.remove_exec(rom_entry, None));
        assert!(!set.matches_exec(CpuId(0), rom_entry));
        assert!(!set.remove_exec(rom_entry, None));
    }

    #[test]
    fn watchpoints_match_overlapping_ranges_and_directions() {
        let mut set = BreakpointSet::new();

        // Zero-length or overflowing watchpoint rejected.
        assert!(!set.add_watch(Watchpoint {
            addr: EffAddr::from_u32(0x1000),
            len: 0,
            kind: WatchKind::Write,
            cpu: None,
        }));

        let wp = Watchpoint {
            addr: EffAddr::from_u32(0x1004),
            len: 4,
            kind: WatchKind::Write,
            cpu: Some(CpuId(0)),
        };
        assert!(set.add_watch(wp));
        assert!(!set.add_watch(wp));

        // 8-byte write at 0x1000..0x1008 overlaps 0x1004..0x1008 on CpuId(0).
        assert_eq!(
            set.matches_watch(CpuId(0), EffAddr::from_u32(0x1000), 8, true),
            Some(&wp)
        );
        // Read does not match Write watchpoint; CpuId(1) does not match CpuId(0) watchpoint.
        assert_eq!(
            set.matches_watch(CpuId(0), EffAddr::from_u32(0x1000), 8, false),
            None
        );
        assert_eq!(
            set.matches_watch(CpuId(1), EffAddr::from_u32(0x1000), 8, true),
            None
        );
        // Adjacent non-overlapping range does not match.
        assert_eq!(
            set.matches_watch(CpuId(0), EffAddr::from_u32(0x1008), 4, true),
            None
        );

        assert!(set.remove_watch(
            EffAddr::from_u32(0x1004),
            4,
            WatchKind::Write,
            Some(CpuId(0))
        ));
        assert!(set.is_empty());
    }
}
