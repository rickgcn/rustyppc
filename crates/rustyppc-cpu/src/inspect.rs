//! Side-effect-free CPU, MMU, virtual-memory, and GDB register inspection helpers.
//!
//! All virtual address translations go through [`crate::ppc::mmu::translate_readonly`],
//! ensuring page-table `R`/`C` bits are never altered and `DABR` watchpoints never fire
//! while inspecting guest memory.

use std::error::Error;
use std::fmt::{self, Write as _};
use std::sync::OnceLock;

use rustyppc_core::addr::{EffAddr, PhysAddr};
use rustyppc_core::bus::{BusFault, MemoryBus};

use crate::cpu::Cpu;
use crate::ppc::mmu::{self, AccessKind, TranslateError, Translation};
use crate::ppc::state::Ppc32State;

const PAGE_SIZE: u32 = 4096;

/// Byte length of the standard 32-bit `PowerPC` GDB `g`/`G` register packet (`r0..31`, `f0..31`,
/// `pc`, `msr`, `cr`, `lr`, `ctr`, `xer`, `fpscr`).
pub const PPC32_GDB_REG_BYTES: usize = 32 * 4 + 32 * 8 + 7 * 4;

/// Failure returned by virtual-memory inspection or patching operations.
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

/// Returns the standard 32-bit `PowerPC` GDB `target.xml` description.
pub fn ppc32_gdb_target_xml() -> &'static str {
    static XML: OnceLock<String> = OnceLock::new();
    XML.get_or_init(|| {
        let mut xml = String::from(
            "<?xml version=\"1.0\"?>\
             <!DOCTYPE target SYSTEM \"gdb-target.dtd\">\
             <target version=\"1.0\">\
             <architecture>powerpc:common</architecture>\
             <feature name=\"org.gnu.gdb.power.core\">",
        );
        for i in 0..32 {
            let _ = write!(xml, "<reg name=\"r{i}\" bitsize=\"32\" regnum=\"{i}\"/>");
        }
        xml.push_str(
            "<reg name=\"pc\" bitsize=\"32\" type=\"code_ptr\" regnum=\"64\"/>\
             <reg name=\"msr\" bitsize=\"32\" regnum=\"65\"/>\
             <reg name=\"cr\" bitsize=\"32\" regnum=\"66\"/>\
             <reg name=\"lr\" bitsize=\"32\" type=\"code_ptr\" regnum=\"67\"/>\
             <reg name=\"ctr\" bitsize=\"32\" regnum=\"68\"/>\
             <reg name=\"xer\" bitsize=\"32\" regnum=\"69\"/>\
             </feature>\
             <feature name=\"org.gnu.gdb.power.fpu\">",
        );
        for i in 0..32 {
            let regnum = 32 + i;
            let _ = write!(
                xml,
                "<reg name=\"f{i}\" bitsize=\"64\" type=\"ieee_double\" regnum=\"{regnum}\"/>"
            );
        }
        xml.push_str(
            "<reg name=\"fpscr\" bitsize=\"32\" group=\"float\" regnum=\"70\"/>\
             </feature></target>",
        );
        xml
    })
}

/// Serializes all architectural registers of `cpu` into GDB `g` big-endian byte layout.
pub fn gdb_read_all_regs(cpu: &Cpu) -> Vec<u8> {
    match cpu {
        Cpu::Ppc32(core) => {
            let st = core.state();
            let mut raw = Vec::with_capacity(PPC32_GDB_REG_BYTES);
            for &g in &st.gpr {
                raw.extend_from_slice(&g.to_be_bytes());
            }
            for &f in &st.fpr {
                raw.extend_from_slice(&f.to_be_bytes());
            }
            raw.extend_from_slice(&st.pc.to_be_bytes());
            raw.extend_from_slice(&st.msr.to_be_bytes());
            raw.extend_from_slice(&st.cr.to_be_bytes());
            raw.extend_from_slice(&st.lr.to_be_bytes());
            raw.extend_from_slice(&st.ctr.to_be_bytes());
            raw.extend_from_slice(&st.xer.to_be_bytes());
            raw.extend_from_slice(&st.fpscr.to_be_bytes());
            raw
        }
    }
}

/// Restores all architectural registers of `cpu` from a GDB `G` payload; returns `false` on size mismatch.
pub fn gdb_write_all_regs(cpu: &mut Cpu, raw: &[u8]) -> bool {
    match cpu {
        Cpu::Ppc32(core) => {
            if raw.len() != PPC32_GDB_REG_BYTES {
                return false;
            }
            let st = core.state_mut();
            let mut pos = 0usize;
            for g in &mut st.gpr {
                *g = read_be_u32(&raw[pos..pos + 4]);
                pos += 4;
            }
            for f in &mut st.fpr {
                *f = read_be_u64(&raw[pos..pos + 8]);
                pos += 8;
            }
            st.pc = read_be_u32(&raw[pos..pos + 4]);
            st.msr = read_be_u32(&raw[pos + 4..pos + 8]);
            st.cr = read_be_u32(&raw[pos + 8..pos + 12]);
            st.lr = read_be_u32(&raw[pos + 12..pos + 16]);
            st.ctr = read_be_u32(&raw[pos + 16..pos + 20]);
            st.xer = read_be_u32(&raw[pos + 20..pos + 24]);
            st.fpscr = read_be_u32(&raw[pos + 24..pos + 28]);
            true
        }
    }
}

/// Reads a single GDB register `regnum` from `cpu` in big-endian byte order.
pub fn gdb_read_reg(cpu: &Cpu, regnum: u32) -> Option<Vec<u8>> {
    match cpu {
        Cpu::Ppc32(core) => {
            let st = core.state();
            match regnum {
                0..=31 => Some(st.gpr[regnum as usize].to_be_bytes().to_vec()),
                32..=63 => Some(st.fpr[(regnum - 32) as usize].to_be_bytes().to_vec()),
                64 => Some(st.pc.to_be_bytes().to_vec()),
                65 => Some(st.msr.to_be_bytes().to_vec()),
                66 => Some(st.cr.to_be_bytes().to_vec()),
                67 => Some(st.lr.to_be_bytes().to_vec()),
                68 => Some(st.ctr.to_be_bytes().to_vec()),
                69 => Some(st.xer.to_be_bytes().to_vec()),
                70 => Some(st.fpscr.to_be_bytes().to_vec()),
                _ => None,
            }
        }
    }
}

/// Writes a single GDB register `regnum` on `cpu`; returns `false` if `regnum` or `bytes.len()` is invalid.
pub fn gdb_write_reg(cpu: &mut Cpu, regnum: u32, bytes: &[u8]) -> bool {
    match cpu {
        Cpu::Ppc32(core) => {
            let st = core.state_mut();
            match regnum {
                0..=31 if bytes.len() == 4 => {
                    st.gpr[regnum as usize] = read_be_u32(bytes);
                    true
                }
                32..=63 if bytes.len() == 8 => {
                    st.fpr[(regnum - 32) as usize] = read_be_u64(bytes);
                    true
                }
                64 if bytes.len() == 4 => {
                    st.pc = read_be_u32(bytes);
                    true
                }
                65 if bytes.len() == 4 => {
                    st.msr = read_be_u32(bytes);
                    true
                }
                66 if bytes.len() == 4 => {
                    st.cr = read_be_u32(bytes);
                    true
                }
                67 if bytes.len() == 4 => {
                    st.lr = read_be_u32(bytes);
                    true
                }
                68 if bytes.len() == 4 => {
                    st.ctr = read_be_u32(bytes);
                    true
                }
                69 if bytes.len() == 4 => {
                    st.xer = read_be_u32(bytes);
                    true
                }
                70 if bytes.len() == 4 => {
                    st.fpscr = read_be_u32(bytes);
                    true
                }
                _ => false,
            }
        }
    }
}

/// Updates the program counter of `cpu`.
pub fn gdb_set_pc(cpu: &mut Cpu, addr: EffAddr) {
    match cpu {
        Cpu::Ppc32(core) => core.state_mut().pc = addr.as_u32(),
    }
}

fn read_be_u32(bytes: &[u8]) -> u32 {
    u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
}

fn read_be_u64(bytes: &[u8]) -> u64 {
    u64::from_be_bytes([
        bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
    ])
}

#[cfg(test)]
mod tests {
    use rustyppc_core::bus::BusResult;
    use rustyppc_core::irq::CpuId;

    use super::*;
    use crate::ppc::exception::msr;
    use crate::ppc::{Ppc32Cpu, mpc750};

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
        core.state_mut().sr[1] = 0x2000_0000 | vsid;
        core.state_mut().msr = msr::DR | msr::PR;
        core.state_mut().dabr = 0x1000_0FF8 | 0b111;

        let pteg0 = install_pte(&mut bus, sdr1, vsid, 0x1000_0000, 0x0002_0000, 0b11);
        let pteg1 = install_pte(&mut bus, sdr1, vsid, 0x1000_1000, 0x0002_4000, 0b10);
        let pte1_orig0 = bus.read_be32(pteg0 + 4);
        let pte1_orig1 = bus.read_be32(pteg1 + 4);

        bus.ram[0x2_0FFE] = 0xAA;
        bus.ram[0x2_0FFF] = 0xBB;
        bus.ram[0x2_4000] = 0xCC;
        bus.ram[0x2_4001] = 0xDD;

        let cpu = Cpu::ppc32(core);

        let mut buf = [0u8; 4];
        read_virtual(&cpu, EffAddr::from_u32(0x1000_0FFE), &mut buf, &mut bus).unwrap();
        assert_eq!(buf, [0xAA, 0xBB, 0xCC, 0xDD]);
        assert_eq!(bus.read_be32(pteg0 + 4), pte1_orig0);
        assert_eq!(bus.read_be32(pteg1 + 4), pte1_orig1);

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
    fn format_ppc32_regs_and_gdb_serialization_roundtrip() {
        let mut core = Ppc32Cpu::new(CpuId(0), &mpc750::PROFILE, 0);
        core.state_mut().gpr[3] = 0x1234_5678;
        let dump = format_ppc32_regs(core.state());
        assert!(dump.contains("PC=0xFFF00100"));
        assert!(dump.contains("r03=0x12345678"));

        let mut cpu = Cpu::ppc32(core);
        assert!(ppc32_gdb_target_xml().contains("<architecture>powerpc:common</architecture>"));
        assert!(gdb_write_reg(&mut cpu, 33, &1.5_f64.to_be_bytes()));
        assert_eq!(
            gdb_read_reg(&cpu, 33).unwrap(),
            1.5_f64.to_be_bytes().to_vec()
        );
        let blob = gdb_read_all_regs(&cpu);
        assert_eq!(blob.len(), PPC32_GDB_REG_BYTES);
        assert!(gdb_write_reg(&mut cpu, 3, &0u32.to_be_bytes()));
        assert!(gdb_write_all_regs(&mut cpu, &blob));
        assert_eq!(gdb_read_reg(&cpu, 3).unwrap(), 0x1234_5678u32.to_be_bytes());
    }
}
