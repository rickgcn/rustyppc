//! Architectural and implementation-dependent register state for 32-bit `PowerPC` cores.

use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};

use crate::ppc::profile::Ppc32Profile;

/// `MSR` hard-reset value: only `MSR[IP]` (bit 25, MSB-0) is set (`MPC750UM Table 2-19`).
pub const MSR_RESET_VALUE: u32 = 0x0000_0040;

/// `DEC` hard-reset value (`MPC750UM Table 2-19`).
pub const DEC_RESET_VALUE: u32 = 0xFFFF_FFFF;

/// Upper/lower Block Address Translation register pair (`IBATn` or `DBATn`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BatPair {
    pub upper: u32,
    pub lower: u32,
}

// TODO: add optional AltiVec/VMX register state when implementing MPC7400+ models.

/// Full register state of a 32-bit `PowerPC` processor core.
///
/// Uses `#[repr(C)]` with hot execution registers grouped at the front to preserve
/// cache locality and stable field offsets for a future JIT backend. Floating-point
/// registers are stored as raw IEEE 754 `u64` bit patterns so load/store operations
/// preserve NaN payloads and signed zeros verbatim.
#[repr(C)]
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ppc32State {
    // --- Hot execution state ---
    pub gpr: [u32; 32],
    pub fpr: [u64; 32],
    pub pc: u32,
    pub cr: u32,
    pub xer: u32,
    pub lr: u32,
    pub ctr: u32,
    pub msr: u32,
    pub fpscr: u32,
    pub cycles: u64,

    // --- Architectural MMU and exception SPRs ---
    pub sr: [u32; 16],
    /// Instruction BAT pairs (models with 4 BATs expose indices `0..4`).
    pub ibat: [BatPair; 8],
    /// Data BAT pairs (models with 4 BATs expose indices `0..4`).
    pub dbat: [BatPair; 8],
    pub sdr1: u32,
    pub srr0: u32,
    pub srr1: u32,
    pub dar: u32,
    pub dsisr: u32,
    /// `SPRG0..SPRG7` (models with 4 `SPRG`s expose indices `0..4`).
    pub sprg: [u32; 8],
    pub dec: u32,
    pub tb: u64,
    pub ear: u32,

    // --- Implementation-dependent, debug, and performance-monitor SPRs ---
    pub pvr: u32,
    pub hid0: u32,
    pub hid1: u32,
    pub l2cr: u32,
    pub l3cr: u32,
    pub ictc: u32,
    pub iabr: u32,
    pub dabr: u32,
    pub mmcr: [u32; 3],
    pub pmc: [u32; 6],
    pub sia: u32,
    pub thrm: [u32; 3],

    /// Active `lwarx`/`stwcx.` physical granule reservation (`MPC750UM Table 2-19`, `§3.3.5.3`).
    pub reservation: Option<u32>,
    /// Latched Decrementer exception pending on `DEC` MSB `0 -> 1` transition (`MPCFPE32B §2.3.13.1`, `§6.4.9`).
    pub dec_pending: bool,
    // TODO: add optional cold AltiVec state here when implementing MPC7400+ models.
}

impl Ppc32State {
    pub fn new(profile: &Ppc32Profile, hid1_pll: u32) -> Self {
        let mut state = Self {
            gpr: [0; 32],
            fpr: [0; 32],
            pc: 0,
            cr: 0,
            xer: 0,
            lr: 0,
            ctr: 0,
            msr: 0,
            fpscr: 0,
            cycles: 0,
            sr: [0; 16],
            ibat: [BatPair::default(); 8],
            dbat: [BatPair::default(); 8],
            sdr1: 0,
            srr0: 0,
            srr1: 0,
            dar: 0,
            dsisr: 0,
            sprg: [0; 8],
            dec: 0,
            tb: 0,
            ear: 0,
            pvr: 0,
            hid0: 0,
            hid1: 0,
            l2cr: 0,
            l3cr: 0,
            ictc: 0,
            iabr: 0,
            dabr: 0,
            mmcr: [0; 3],
            pmc: [0; 6],
            sia: 0,
            thrm: [0; 3],
            reservation: None,
            dec_pending: false,
        };
        state.hard_reset(profile, hid1_pll);
        state
    }

    /// Resets all architectural and chip registers to deterministic power-on values
    /// (`MPC750UM Table 2-19`).
    ///
    /// Registers specified as undefined at hard reset (`GPR`, `FPR`, `CR`, `CTR`,
    /// `BAT`, `SR`, `PMC`) are zeroed for deterministic execution.
    pub fn hard_reset(&mut self, profile: &Ppc32Profile, hid1_pll: u32) {
        self.gpr = [0; 32];
        self.fpr = [0; 32];
        self.pc = profile.reset_vector;
        self.cr = 0;
        self.xer = 0;
        self.lr = 0;
        self.ctr = 0;
        self.msr = MSR_RESET_VALUE;
        self.fpscr = 0;
        self.cycles = 0;

        self.sr = [0; 16];
        self.ibat = [BatPair::default(); 8];
        self.dbat = [BatPair::default(); 8];
        self.sdr1 = 0;
        self.srr0 = 0;
        self.srr1 = 0;
        self.dar = 0;
        self.dsisr = 0;
        self.sprg = [0; 8];
        self.dec = DEC_RESET_VALUE;
        self.tb = 0;
        self.ear = 0;

        self.pvr = profile.pvr;
        self.hid0 = 0;
        self.hid1 = hid1_pll;
        self.l2cr = 0;
        self.l3cr = 0;
        self.ictc = 0;
        self.iabr = 0;
        self.dabr = 0;
        self.mmcr = [0; 3];
        self.pmc = [0; 6];
        self.sia = 0;
        self.thrm = [0; 3];
        self.reservation = None;
        self.dec_pending = false;
    }
}

impl Snapshotable for Ppc32State {
    fn snapshot_id(&self) -> &'static str {
        "cpu.ppc32"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        for &r in &self.gpr {
            writer.write_u32(r)?;
        }
        for &f in &self.fpr {
            writer.write_u64(f)?;
        }
        writer.write_u32(self.pc)?;
        writer.write_u32(self.cr)?;
        writer.write_u32(self.xer)?;
        writer.write_u32(self.lr)?;
        writer.write_u32(self.ctr)?;
        writer.write_u32(self.msr)?;
        writer.write_u32(self.fpscr)?;
        writer.write_u64(self.cycles)?;

        for &s in &self.sr {
            writer.write_u32(s)?;
        }
        for &b in &self.ibat {
            writer.write_u32(b.upper)?;
            writer.write_u32(b.lower)?;
        }
        for &b in &self.dbat {
            writer.write_u32(b.upper)?;
            writer.write_u32(b.lower)?;
        }
        writer.write_u32(self.sdr1)?;
        writer.write_u32(self.srr0)?;
        writer.write_u32(self.srr1)?;
        writer.write_u32(self.dar)?;
        writer.write_u32(self.dsisr)?;
        for &s in &self.sprg {
            writer.write_u32(s)?;
        }
        writer.write_u32(self.dec)?;
        writer.write_u64(self.tb)?;
        writer.write_u32(self.ear)?;

        writer.write_u32(self.pvr)?;
        writer.write_u32(self.hid0)?;
        writer.write_u32(self.hid1)?;
        writer.write_u32(self.l2cr)?;
        writer.write_u32(self.l3cr)?;
        writer.write_u32(self.ictc)?;
        writer.write_u32(self.iabr)?;
        writer.write_u32(self.dabr)?;
        for &m in &self.mmcr {
            writer.write_u32(m)?;
        }
        for &p in &self.pmc {
            writer.write_u32(p)?;
        }
        writer.write_u32(self.sia)?;
        for &t in &self.thrm {
            writer.write_u32(t)?;
        }
        match self.reservation {
            Some(addr) => {
                writer.write_bool(true)?;
                writer.write_u32(addr)?;
            }
            None => writer.write_bool(false)?,
        }
        writer.write_bool(self.dec_pending)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        for r in &mut self.gpr {
            *r = reader.read_u32()?;
        }
        for f in &mut self.fpr {
            *f = reader.read_u64()?;
        }
        self.pc = reader.read_u32()?;
        self.cr = reader.read_u32()?;
        self.xer = reader.read_u32()?;
        self.lr = reader.read_u32()?;
        self.ctr = reader.read_u32()?;
        self.msr = reader.read_u32()?;
        self.fpscr = reader.read_u32()?;
        self.cycles = reader.read_u64()?;

        for s in &mut self.sr {
            *s = reader.read_u32()?;
        }
        for b in &mut self.ibat {
            b.upper = reader.read_u32()?;
            b.lower = reader.read_u32()?;
        }
        for b in &mut self.dbat {
            b.upper = reader.read_u32()?;
            b.lower = reader.read_u32()?;
        }
        self.sdr1 = reader.read_u32()?;
        self.srr0 = reader.read_u32()?;
        self.srr1 = reader.read_u32()?;
        self.dar = reader.read_u32()?;
        self.dsisr = reader.read_u32()?;
        for s in &mut self.sprg {
            *s = reader.read_u32()?;
        }
        self.dec = reader.read_u32()?;
        self.tb = reader.read_u64()?;
        self.ear = reader.read_u32()?;

        self.pvr = reader.read_u32()?;
        self.hid0 = reader.read_u32()?;
        self.hid1 = reader.read_u32()?;
        self.l2cr = reader.read_u32()?;
        self.l3cr = reader.read_u32()?;
        self.ictc = reader.read_u32()?;
        self.iabr = reader.read_u32()?;
        self.dabr = reader.read_u32()?;
        for m in &mut self.mmcr {
            *m = reader.read_u32()?;
        }
        for p in &mut self.pmc {
            *p = reader.read_u32()?;
        }
        self.sia = reader.read_u32()?;
        for t in &mut self.thrm {
            *t = reader.read_u32()?;
        }
        self.reservation = if reader.read_bool()? {
            Some(reader.read_u32()?)
        } else {
            None
        };
        self.dec_pending = reader.read_bool()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ppc::mpc750;

    struct VecCodec {
        buf: Vec<u8>,
        pos: usize,
    }

    impl VecCodec {
        fn new() -> Self {
            Self {
                buf: Vec::new(),
                pos: 0,
            }
        }
    }

    impl SnapshotWriter for VecCodec {
        fn write_bool(&mut self, val: bool) -> SnapshotResult<()> {
            self.buf.push(u8::from(val));
            Ok(())
        }
        fn write_u8(&mut self, val: u8) -> SnapshotResult<()> {
            self.buf.push(val);
            Ok(())
        }
        fn write_u16(&mut self, val: u16) -> SnapshotResult<()> {
            self.buf.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }
        fn write_u32(&mut self, val: u32) -> SnapshotResult<()> {
            self.buf.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }
        fn write_u64(&mut self, val: u64) -> SnapshotResult<()> {
            self.buf.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }
        fn write_i64(&mut self, val: i64) -> SnapshotResult<()> {
            self.buf.extend_from_slice(&val.to_le_bytes());
            Ok(())
        }
        fn write_bytes(&mut self, data: &[u8]) -> SnapshotResult<()> {
            self.write_u32(data.len() as u32)?;
            self.buf.extend_from_slice(data);
            Ok(())
        }
    }

    impl SnapshotReader for VecCodec {
        fn read_bool(&mut self) -> SnapshotResult<bool> {
            match self.read_u8()? {
                0 => Ok(false),
                1 => Ok(true),
                _ => Err(SnapshotError::CorruptData("invalid bool")),
            }
        }
        fn read_u8(&mut self) -> SnapshotResult<u8> {
            let mut b = [0u8; 1];
            self.read_exact(&mut b)?;
            Ok(b[0])
        }
        fn read_u16(&mut self) -> SnapshotResult<u16> {
            let mut b = [0u8; 2];
            self.read_exact(&mut b)?;
            Ok(u16::from_le_bytes(b))
        }
        fn read_u32(&mut self) -> SnapshotResult<u32> {
            let mut b = [0u8; 4];
            self.read_exact(&mut b)?;
            Ok(u32::from_le_bytes(b))
        }
        fn read_u64(&mut self) -> SnapshotResult<u64> {
            let mut b = [0u8; 8];
            self.read_exact(&mut b)?;
            Ok(u64::from_le_bytes(b))
        }
        fn read_i64(&mut self) -> SnapshotResult<i64> {
            let mut b = [0u8; 8];
            self.read_exact(&mut b)?;
            Ok(i64::from_le_bytes(b))
        }
        fn read_exact(&mut self, dst: &mut [u8]) -> SnapshotResult<()> {
            let end = self
                .pos
                .checked_add(dst.len())
                .ok_or(SnapshotError::UnexpectedEof)?;
            let slice = self
                .buf
                .get(self.pos..end)
                .ok_or(SnapshotError::UnexpectedEof)?;
            dst.copy_from_slice(slice);
            self.pos = end;
            Ok(())
        }
        fn read_bytes(&mut self) -> SnapshotResult<Vec<u8>> {
            let len = self.read_u32()? as usize;
            let mut out = vec![0u8; len];
            self.read_exact(&mut out)?;
            Ok(out)
        }
    }

    #[test]
    fn hard_reset_matches_mpc750_table() {
        let hid1 = mpc750::hid1_from_pll_cfg(0b0101);
        let state = Ppc32State::new(&mpc750::PROFILE, hid1);

        assert_eq!(state.pc, 0xFFF0_0100);
        assert_eq!(state.msr, MSR_RESET_VALUE);
        assert_eq!(state.dec, DEC_RESET_VALUE);
        assert_eq!(state.pvr, mpc750::PVR_REV_2_2);
        assert_eq!(state.hid1, 0x5000_0000);
        assert_eq!(state.reservation, None);
        assert!(!state.dec_pending);
    }

    #[test]
    fn snapshot_roundtrip_preserves_state() {
        let mut src = Ppc32State::new(&mpc750::PROFILE, 0);
        src.gpr[3] = 0xDEAD_BEEF;
        src.fpr[1] = 0x7FF8_0000_0000_0042; // quiet NaN with payload preserved verbatim
        src.pc = 0xFFF0_0104;
        src.tb = 0x0123_4567_89AB_CDEF;
        src.reservation = Some(0x0010_0020);
        src.dec_pending = true;

        let mut codec = VecCodec::new();
        src.save_state(&mut codec).unwrap();

        let mut dst = Ppc32State::new(&mpc750::PROFILE, 0);
        dst.load_state(1, &mut codec).unwrap();
        assert_eq!(src, dst);
    }
}
