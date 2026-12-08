//! Side-effect-free CPU, MMU, and virtual-memory inspection helpers.
//!
//! All virtual address translations go through [`rustyppc_cpu::ppc::mmu::translate_readonly`],
//! ensuring page-table `R`/`C` bits are never altered and `DABR` watchpoints never fire
//! while inspecting guest memory.

use std::error::Error;
use std::fmt;

use rustyppc_core::addr::{EffAddr, PhysAddr};
use rustyppc_core::bus::{BusFault, MemoryBus};
use rustyppc_cpu::cpu::Cpu;
use rustyppc_cpu::ppc::mmu::{self, AccessKind, TranslateError, Translation};
use rustyppc_cpu::ppc::state::Ppc32State;

const PAGE_SIZE: u32 = 4096;

/// Failure returned by debugger virtual-memory inspection or patching operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InspectError {
    /// Guest MMU translation failed (page unmapped, protection denied, or page-table bus fault).
    Translation(TranslateError),
    /// Physical bus read/write failed after successful translation.
    Bus(BusFault),
}

impl fmt::Display for InspectError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Translation(err) => write!(f, "virtual address translation failed: {err:?}"),
            Self::Bus(fault) => write!(f, "physical bus fault during inspection: {fault:?}"),
        }
    }
}

impl Error for InspectError {}

/// Protection policy applied by [`write_virtual`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WritePolicy {
    /// Enforce guest write permissions (`AccessKind::Store`).
    EnforceGuest,
    /// Resolve readable pages via `AccessKind::Load` so debuggers can patch read-only pages.
    BypassProtection,
}

/// Translates `ea` without updating `R`/`C` bits or triggering `DABR`.
pub fn translate_va<B: MemoryBus>(
    cpu: &Cpu,
    ea: EffAddr,
    kind: AccessKind,
    bus: &mut B,
) -> Result<Translation, InspectError> {
    match cpu {
        Cpu::Ppc32(core) => {
            mmu::translate_readonly(core.state(), core.profile(), ea.as_u32(), kind, bus)
                .map_err(InspectError::Translation)
        }
    }
}

/// Reads `dst.len()` bytes starting at virtual address `ea`, splitting transparently across
/// 4 KiB page boundaries without mutating MMU state.
pub fn read_virtual<B: MemoryBus>(
    cpu: &Cpu,
    ea: EffAddr,
    dst: &mut [u8],
    bus: &mut B,
) -> Result<(), InspectError> {
    if dst.is_empty() {
        return Ok(());
    }

    let mut cursor = ea.as_u32();
    let mut offset = 0usize;
    while offset < dst.len() {
        let tr = translate_va(cpu, EffAddr::from_u32(cursor), AccessKind::Load, bus)?;
        let page_rem = (PAGE_SIZE - (cursor & (PAGE_SIZE - 1))) as usize;
        let chunk = (dst.len() - offset).min(page_rem);
        let base_pa = tr.phys.as_u32();
        for i in 0..chunk {
            let pa = PhysAddr::from_u32(base_pa.wrapping_add(i as u32));
            dst[offset + i] = bus.read_u8(pa).map_err(InspectError::Bus)?;
        }
        cursor = cursor.wrapping_add(chunk as u32);
        offset += chunk;
    }
    Ok(())
}

/// Writes `src` starting at virtual address `ea`, splitting across 4 KiB page boundaries.
///
/// Validates translation for every touched page before writing the first byte so a
/// translation fault on a later page never leaves earlier pages partially modified.
pub fn write_virtual<B: MemoryBus>(
    cpu: &Cpu,
    ea: EffAddr,
    src: &[u8],
    policy: WritePolicy,
    bus: &mut B,
) -> Result<(), InspectError> {
    if src.is_empty() {
        return Ok(());
    }

    let kind = match policy {
        WritePolicy::EnforceGuest => AccessKind::Store,
        WritePolicy::BypassProtection => AccessKind::Load,
    };

    // Pass 1: verify every touched page translates cleanly before committing any bytes.
    let mut check_cursor = ea.as_u32();
    let mut check_offset = 0usize;
    while check_offset < src.len() {
        let _ = translate_va(cpu, EffAddr::from_u32(check_cursor), kind, bus)?;
        let page_rem = (PAGE_SIZE - (check_cursor & (PAGE_SIZE - 1))) as usize;
        let chunk = (src.len() - check_offset).min(page_rem);
        check_cursor = check_cursor.wrapping_add(chunk as u32);
        check_offset += chunk;
    }

    // Pass 2: perform physical writes page by page.
    let mut cursor = ea.as_u32();
    let mut offset = 0usize;
    while offset < src.len() {
        let tr = translate_va(cpu, EffAddr::from_u32(cursor), kind, bus)?;
        let page_rem = (PAGE_SIZE - (cursor & (PAGE_SIZE - 1))) as usize;
        let chunk = (src.len() - offset).min(page_rem);
        let base_pa = tr.phys.as_u32();
        for i in 0..chunk {
            let pa = PhysAddr::from_u32(base_pa.wrapping_add(i as u32));
            bus.write_u8(pa, src[offset + i])
                .map_err(InspectError::Bus)?;
        }
        cursor = cursor.wrapping_add(chunk as u32);
        offset += chunk;
    }
    Ok(())
}

/// Writes a compact, human-readable 32-bit `PowerPC` register dump into `out`.
pub fn write_ppc32_regs(state: &Ppc32State, out: &mut impl fmt::Write) -> fmt::Result {
    writeln!(
        out,
        "PC={:#010X}  MSR={:#010X}  CR={:#010X}  XER={:#010X}",
        state.pc, state.msr, state.cr, state.xer
    )?;
    writeln!(
        out,
        "LR={:#010X}  CTR={:#010X}  FPSCR={:#010X}  CYCLES={}",
        state.lr, state.ctr, state.fpscr, state.cycles
    )?;
    writeln!(
        out,
        "SRR0={:#010X} SRR1={:#010X} DAR={:#010X} DSISR={:#010X}",
        state.srr0, state.srr1, state.dar, state.dsisr
    )?;
    writeln!(
        out,
        "SDR1={:#010X} HID0={:#010X} DEC={:#010X} TB={:#018X}",
        state.sdr1, state.hid0, state.dec, state.tb
    )?;
    for row in 0..8 {
        let base = row * 4;
        writeln!(
            out,
            "r{:02}={:#010X} r{:02}={:#010X} r{:02}={:#010X} r{:02}={:#010X}",
            base,
            state.gpr[base],
            base + 1,
            state.gpr[base + 1],
            base + 2,
            state.gpr[base + 2],
            base + 3,
            state.gpr[base + 3],
        )?;
    }
    Ok(())
}

pub fn format_ppc32_regs(state: &Ppc32State) -> String {
    let mut out = String::new();
    let _ = write_ppc32_regs(state, &mut out);
    out
}

#[cfg(test)]
mod tests {
    use rustyppc_core::bus::BusResult;
    use rustyppc_core::irq::CpuId;
    use rustyppc_cpu::ppc::exception::msr;
    use rustyppc_cpu::ppc::{Ppc32Cpu, mpc750};

    use super::*;

    struct FlatBus {
        ram: Vec<u8>,
    }

    impl FlatBus {
        fn new(size: usize) -> Self {
            Self { ram: vec![0; size] }
        }

        fn write_be32(&mut self, pa: u32, val: u32) {
            let idx = pa as usize;
            self.ram[idx..idx + 4].copy_from_slice(&val.to_be_bytes());
        }

        fn read_be32(&self, pa: u32) -> u32 {
            let idx = pa as usize;
            u32::from_be_bytes([
                self.ram[idx],
                self.ram[idx + 1],
                self.ram[idx + 2],
                self.ram[idx + 3],
            ])
        }
    }

    impl MemoryBus for FlatBus {
        fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8> {
            self.ram
                .get(addr.as_u32() as usize)
                .copied()
                .ok_or(BusFault::Unmapped)
        }
        fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16> {
            let idx = addr.as_u32() as usize;
            let b = self.ram.get(idx..idx + 2).ok_or(BusFault::Unmapped)?;
            Ok(u16::from_be_bytes([b[0], b[1]]))
        }
        fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
            let idx = addr.as_u32() as usize;
            let b = self.ram.get(idx..idx + 4).ok_or(BusFault::Unmapped)?;
            Ok(u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
        }
        fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64> {
            let idx = addr.as_u32() as usize;
            let b = self.ram.get(idx..idx + 8).ok_or(BusFault::Unmapped)?;
            Ok(u64::from_be_bytes([
                b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
            ]))
        }
        fn write_u8(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
            let slot = self
                .ram
                .get_mut(addr.as_u32() as usize)
                .ok_or(BusFault::Unmapped)?;
            *slot = val;
            Ok(())
        }
        fn write_u16(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
            let idx = addr.as_u32() as usize;
            let dst = self.ram.get_mut(idx..idx + 2).ok_or(BusFault::Unmapped)?;
            dst.copy_from_slice(&val.to_be_bytes());
            Ok(())
        }
        fn write_u32(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
            let idx = addr.as_u32() as usize;
            let dst = self.ram.get_mut(idx..idx + 4).ok_or(BusFault::Unmapped)?;
            dst.copy_from_slice(&val.to_be_bytes());
            Ok(())
        }
        fn write_u64(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
            let idx = addr.as_u32() as usize;
            let dst = self.ram.get_mut(idx..idx + 8).ok_or(BusFault::Unmapped)?;
            dst.copy_from_slice(&val.to_be_bytes());
            Ok(())
        }
    }

    fn install_pte(bus: &mut FlatBus, sdr1: u32, vsid: u32, ea: u32, pa_page: u32, pp: u32) -> u32 {
        let page_index = (ea >> 12) & 0xFFFF;
        let api = (ea >> 22) & 0x3F;
        let hash = (vsid & 0x7_FFFF) ^ page_index;
        let pteg_pa = (sdr1 & 0xFFFF_0000) | ((hash & 0x3FF) << 6);
        let pte0 = 0x8000_0000 | (vsid << 7) | api;
        let pte1 = (pa_page & 0xFFFF_F000) | (0b0010 << 3) | (pp & 0x3);
        bus.write_be32(pteg_pa, pte0);
        bus.write_be32(pteg_pa + 4, pte1);
        pteg_pa
    }

    #[test]
    fn cross_page_read_and_write_are_side_effect_free_and_atomic_on_fault() {
        let mut core = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        let mut bus = FlatBus::new(0x3_0000);

        let sdr1 = 0x0001_0000u32;
        let vsid = 0x15u32;
        core.state_mut().sdr1 = sdr1;
        core.state_mut().sr[1] = 0x2000_0000 | vsid; // Ku=1
        core.state_mut().msr = msr::DR | msr::PR;
        // Arm DABR on VA 0x1000_0FFE to verify inspection never triggers DABR.
        core.state_mut().dabr = 0x1000_0FF8 | 0b111;

        // Map page 0 (VA 0x1000_0000 -> PA 0x0002_0000, read-only PP=0b11)
        // and page 1 (VA 0x1000_1000 -> PA 0x0002_4000, read-write PP=0b10).
        let pteg0 = install_pte(&mut bus, sdr1, vsid, 0x1000_0000, 0x0002_0000, 0b11);
        let pteg1 = install_pte(&mut bus, sdr1, vsid, 0x1000_1000, 0x0002_4000, 0b10);
        let pte1_orig0 = bus.read_be32(pteg0 + 4);
        let pte1_orig1 = bus.read_be32(pteg1 + 4);

        bus.ram[0x2_0FFE] = 0xAA;
        bus.ram[0x2_0FFF] = 0xBB;
        bus.ram[0x2_4000] = 0xCC;
        bus.ram[0x2_4001] = 0xDD;

        let cpu = Cpu::ppc32(core);

        // Cross-page read works across non-contiguous physical pages and leaves R/C untouched.
        let mut buf = [0u8; 4];
        read_virtual(&cpu, EffAddr::from_u32(0x1000_0FFE), &mut buf, &mut bus).unwrap();
        assert_eq!(buf, [0xAA, 0xBB, 0xCC, 0xDD]);
        assert_eq!(bus.read_be32(pteg0 + 4), pte1_orig0);
        assert_eq!(bus.read_be32(pteg1 + 4), pte1_orig1);

        // EnforceGuest rejects writing to read-only page 0 and leaves page 1 untouched.
        let err = write_virtual(
            &cpu,
            EffAddr::from_u32(0x1000_0FFE),
            &[1, 2, 3, 4],
            WritePolicy::EnforceGuest,
            &mut bus,
        )
        .unwrap_err();
        assert!(matches!(err, InspectError::Translation(_)));
        assert_eq!(bus.ram[0x2_4000], 0xCC);

        // BypassProtection patches across both pages cleanly.
        write_virtual(
            &cpu,
            EffAddr::from_u32(0x1000_0FFE),
            &[0x11, 0x22, 0x33, 0x44],
            WritePolicy::BypassProtection,
            &mut bus,
        )
        .unwrap();
        assert_eq!(bus.ram[0x2_0FFE], 0x11);
        assert_eq!(bus.ram[0x2_0FFF], 0x22);
        assert_eq!(bus.ram[0x2_4000], 0x33);
        assert_eq!(bus.ram[0x2_4001], 0x44);

        // Cross-page write where page 2 is unmapped must not modify page 1.
        let err = write_virtual(
            &cpu,
            EffAddr::from_u32(0x1000_1FFE),
            &[0x99, 0x88, 0x77, 0x66],
            WritePolicy::BypassProtection,
            &mut bus,
        )
        .unwrap_err();
        assert!(matches!(err, InspectError::Translation(_)));
        assert_eq!(bus.ram[0x2_4FFE], 0);
    }

    #[test]
    fn format_ppc32_regs_includes_core_registers() {
        let mut core = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        core.state_mut().gpr[3] = 0x1234_5678;
        let dump = format_ppc32_regs(core.state());
        assert!(dump.contains("PC=0xFFF00100"));
        assert!(dump.contains("r03=0x12345678"));
    }
}
