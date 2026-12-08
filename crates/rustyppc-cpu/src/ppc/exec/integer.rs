//! 32-bit `PowerPC` integer arithmetic, compare, logical, shift, and rotate instructions
//! (`MPCFPE32B §8.2`, Opcodes 7, 8, 10–15, 20, 21, 23–29, 31).

use core::cmp::Ordering;

use crate::ppc::exec::{
    ExecOutcome, XER_CA, XER_SO, set_cr_field, set_xer_ca, set_xer_ov, update_cr0,
};
use crate::ppc::insn::Insn;
use crate::ppc::state::Ppc32State;

/// Executes `mulli rD, rA, SIMM` (Opcode 7).
pub(crate) fn exec_mulli(state: &mut Ppc32State, insn: Insn) -> ExecOutcome {
    let prod = i64::from(state.gpr[insn.ra()] as i32).wrapping_mul(i64::from(insn.simm()));
    state.gpr[insn.rd()] = prod as u32;
    next_one()
}

/// Executes `subfic rD, rA, SIMM` (Opcode 8).
pub(crate) fn exec_subfic(state: &mut Ppc32State, insn: Insn) -> ExecOutcome {
    let (res, ca, _) = adc(!state.gpr[insn.ra()], insn.simm() as u32, true);
    state.gpr[insn.rd()] = res;
    set_xer_ca(state, ca);
    next_one()
}

/// Executes `cmpli crfD, L, rA, UIMM` (Opcode 10).
pub(crate) fn exec_cmpli(state: &mut Ppc32State, insn: Insn) -> ExecOutcome {
    let a = state.gpr[insn.ra()];
    let b = u32::from(insn.uimm());
    set_cmp_cr(state, insn.crfd(), a.cmp(&b));
    next_one()
}

/// Executes `cmpi crfD, L, rA, SIMM` (Opcode 11).
pub(crate) fn exec_cmpi(state: &mut Ppc32State, insn: Insn) -> ExecOutcome {
    let a = state.gpr[insn.ra()] as i32;
    let b = insn.simm();
    set_cmp_cr(state, insn.crfd(), a.cmp(&b));
    next_one()
}

/// Executes `addic` (Opcode 12) and `addic.` (Opcode 13).
pub(crate) fn exec_addic(state: &mut Ppc32State, insn: Insn, record: bool) -> ExecOutcome {
    let (res, ca, _) = adc(state.gpr[insn.ra()], insn.simm() as u32, false);
    state.gpr[insn.rd()] = res;
    set_xer_ca(state, ca);
    if record {
        update_cr0(state, res);
    }
    next_one()
}

/// Executes `addi` (Opcode 14) and `addis` (Opcode 15), treating `rA = 0` as literal `0`.
pub(crate) fn exec_addi(state: &mut Ppc32State, insn: Insn, shifted: bool) -> ExecOutcome {
    let base = if insn.ra() == 0 {
        0
    } else {
        state.gpr[insn.ra()]
    };
    let imm = if shifted {
        u32::from(insn.uimm()) << 16
    } else {
        insn.simm() as u32
    };
    state.gpr[insn.rd()] = base.wrapping_add(imm);
    next_one()
}

/// Executes `rlwimi` / `rlwimi.` (Opcode 20).
pub(crate) fn exec_rlwimi(state: &mut Ppc32State, insn: Insn) -> ExecOutcome {
    let rot = state.gpr[insn.rs()].rotate_left(insn.sh());
    let mask = rotate_mask(insn.mb(), insn.me());
    let res = (rot & mask) | (state.gpr[insn.ra()] & !mask);
    state.gpr[insn.ra()] = res;
    if insn.rc() {
        update_cr0(state, res);
    }
    next_one()
}

/// Executes `rlwinm` / `rlwinm.` (Opcode 21).
pub(crate) fn exec_rlwinm(state: &mut Ppc32State, insn: Insn) -> ExecOutcome {
    let rot = state.gpr[insn.rs()].rotate_left(insn.sh());
    let res = rot & rotate_mask(insn.mb(), insn.me());
    state.gpr[insn.ra()] = res;
    if insn.rc() {
        update_cr0(state, res);
    }
    next_one()
}

/// Executes `rlwnm` / `rlwnm.` (Opcode 23).
pub(crate) fn exec_rlwnm(state: &mut Ppc32State, insn: Insn) -> ExecOutcome {
    let sh = state.gpr[insn.rb()] & 0x1F;
    let rot = state.gpr[insn.rs()].rotate_left(sh);
    let res = rot & rotate_mask(insn.mb(), insn.me());
    state.gpr[insn.ra()] = res;
    if insn.rc() {
        update_cr0(state, res);
    }
    next_one()
}

/// Executes immediate logical instructions: `ori` (24), `oris` (25), `xori` (26), `xoris` (27),
/// `andi.` (28), and `andis.` (29).
pub(crate) fn exec_logical_imm(state: &mut Ppc32State, insn: Insn) -> ExecOutcome {
    let src = state.gpr[insn.rs()];
    let imm = u32::from(insn.uimm());
    let (res, record) = match insn.opcd() {
        24 => (src | imm, false),
        25 => (src | (imm << 16), false),
        26 => (src ^ imm, false),
        27 => (src ^ (imm << 16), false),
        28 => (src & imm, true),
        29 => (src & (imm << 16), true),
        _ => unreachable!(),
    };
    state.gpr[insn.ra()] = res;
    if record {
        update_cr0(state, res);
    }
    next_one()
}

/// Dispatches integer compare, arithmetic, logical, and shift instructions under Opcode 31.
///
/// Returns `None` for extended opcodes owned by other execution modules.
pub(crate) fn try_exec_opcode_31(state: &mut Ppc32State, insn: Insn) -> Option<ExecOutcome> {
    // 1. X-form instructions (full 10-bit extended opcode, no OE bit).
    match insn.xo10() {
        // cmp crfD, L, rA, rB
        0 => {
            let a = state.gpr[insn.ra()] as i32;
            let b = state.gpr[insn.rb()] as i32;
            set_cmp_cr(state, insn.crfd(), a.cmp(&b));
            return Some(next_one());
        }
        // mulhwu / mulhwu.
        11 => {
            let prod = u64::from(state.gpr[insn.ra()]) * u64::from(state.gpr[insn.rb()]);
            let res = (prod >> 32) as u32;
            state.gpr[insn.rd()] = res;
            if insn.rc() {
                update_cr0(state, res);
            }
            return Some(next_one());
        }
        // slw / slw. (uses low 6 bits of rB; shifts >= 32 yield 0)
        24 => {
            let sh = state.gpr[insn.rb()] & 0x3F;
            let res = if sh >= 32 {
                0
            } else {
                state.gpr[insn.rs()] << sh
            };
            state.gpr[insn.ra()] = res;
            if insn.rc() {
                update_cr0(state, res);
            }
            return Some(next_one());
        }
        // cntlzw / cntlzw.
        26 => {
            let res = state.gpr[insn.rs()].leading_zeros();
            state.gpr[insn.ra()] = res;
            if insn.rc() {
                update_cr0(state, res);
            }
            return Some(next_one());
        }
        // and / and.
        28 => return Some(exec_logic_reg(state, insn, |s, b| s & b)),
        // cmpl crfD, L, rA, rB
        32 => {
            let a = state.gpr[insn.ra()];
            let b = state.gpr[insn.rb()];
            set_cmp_cr(state, insn.crfd(), a.cmp(&b));
            return Some(next_one());
        }
        // andc / andc.
        60 => return Some(exec_logic_reg(state, insn, |s, b| s & !b)),
        // mulhw / mulhw.
        75 => {
            let prod =
                i64::from(state.gpr[insn.ra()] as i32) * i64::from(state.gpr[insn.rb()] as i32);
            let res = (prod >> 32) as u32;
            state.gpr[insn.rd()] = res;
            if insn.rc() {
                update_cr0(state, res);
            }
            return Some(next_one());
        }
        // nor / nor.
        124 => return Some(exec_logic_reg(state, insn, |s, b| !(s | b))),
        // eqv / eqv.
        284 => return Some(exec_logic_reg(state, insn, |s, b| !(s ^ b))),
        // xor / xor.
        316 => return Some(exec_logic_reg(state, insn, |s, b| s ^ b)),
        // orc / orc.
        412 => return Some(exec_logic_reg(state, insn, |s, b| s | !b)),
        // or / or.
        444 => return Some(exec_logic_reg(state, insn, |s, b| s | b)),
        // nand / nand.
        476 => return Some(exec_logic_reg(state, insn, |s, b| !(s & b))),
        // srw / srw. (uses low 6 bits of rB; shifts >= 32 yield 0)
        536 => {
            let sh = state.gpr[insn.rb()] & 0x3F;
            let res = if sh >= 32 {
                0
            } else {
                state.gpr[insn.rs()] >> sh
            };
            state.gpr[insn.ra()] = res;
            if insn.rc() {
                update_cr0(state, res);
            }
            return Some(next_one());
        }
        // sraw / sraw.
        792 => {
            let sh = state.gpr[insn.rb()] & 0x3F;
            exec_sra(state, insn, sh);
            return Some(next_one());
        }
        // srawi / srawi.
        824 => {
            exec_sra(state, insn, insn.sh());
            return Some(next_one());
        }
        // extsh / extsh.
        922 => {
            let res = i32::from(state.gpr[insn.rs()] as i16) as u32;
            state.gpr[insn.ra()] = res;
            if insn.rc() {
                update_cr0(state, res);
            }
            return Some(next_one());
        }
        // extsb / extsb.
        954 => {
            let res = i32::from(state.gpr[insn.rs()] as i8) as u32;
            state.gpr[insn.ra()] = res;
            if insn.rc() {
                update_cr0(state, res);
            }
            return Some(next_one());
        }
        _ => {}
    }

    // 2. XO-form arithmetic instructions (9-bit extended opcode + OE at bit 21).
    let a = state.gpr[insn.ra()];
    let b = state.gpr[insn.rb()];
    let ca_in = (state.xer & XER_CA) != 0;

    let (res, ca_out, ov) = match insn.xo9() {
        // subfc[o][.]
        8 => {
            let (r, c, o) = adc(!a, b, true);
            (r, Some(c), o)
        }
        // addc[o][.]
        10 => {
            let (r, c, o) = adc(a, b, false);
            (r, Some(c), o)
        }
        // subf[o][.]
        40 => {
            let (r, _, o) = adc(!a, b, true);
            (r, None, o)
        }
        // neg[o][.]
        104 => {
            let (r, _, o) = adc(!a, 0, true);
            (r, None, o)
        }
        // subfe[o][.]
        136 => {
            let (r, c, o) = adc(!a, b, ca_in);
            (r, Some(c), o)
        }
        // adde[o][.]
        138 => {
            let (r, c, o) = adc(a, b, ca_in);
            (r, Some(c), o)
        }
        // subfze[o][.]
        200 => {
            let (r, c, o) = adc(!a, 0, ca_in);
            (r, Some(c), o)
        }
        // addze[o][.]
        202 => {
            let (r, c, o) = adc(a, 0, ca_in);
            (r, Some(c), o)
        }
        // subfme[o][.]
        232 => {
            let (r, c, o) = adc(!a, 0xFFFF_FFFF, ca_in);
            (r, Some(c), o)
        }
        // addme[o][.]
        234 => {
            let (r, c, o) = adc(a, 0xFFFF_FFFF, ca_in);
            (r, Some(c), o)
        }
        // mullw[o][.]
        235 => {
            let prod = i64::from(a as i32) * i64::from(b as i32);
            let r = prod as u32;
            let o = prod != i64::from(r as i32);
            (r, None, o)
        }
        // add[o][.]
        266 => {
            let (r, _, o) = adc(a, b, false);
            (r, None, o)
        }
        // divwu[o][.] (never traps on divide-by-zero; MPCFPE32B §8.2)
        459 => match a.checked_div(b) {
            Some(q) => (q, None, false),
            None => (0, None, true),
        },
        // divw[o][.] (never traps on divide-by-zero or i32::MIN / -1; MPCFPE32B §8.2)
        491 => match (a as i32).checked_div(b as i32) {
            Some(q) => (q as u32, None, false),
            None => (0, None, true),
        },
        _ => return None,
    };

    state.gpr[insn.rd()] = res;
    if let Some(ca) = ca_out {
        set_xer_ca(state, ca);
    }
    if insn.oe() {
        set_xer_ov(state, ov);
    }
    if insn.rc() {
        update_cr0(state, res);
    }
    Some(next_one())
}

#[inline]
const fn next_one() -> ExecOutcome {
    ExecOutcome::Next {
        cycles: 1,
        trace_suppressed: false,
    }
}

/// Computes `x + y + cin` returning `(result, carry_out, signed_overflow)`.
#[inline]
const fn adc(x: u32, y: u32, cin: bool) -> (u32, bool, bool) {
    let sum = (x as u64) + (y as u64) + (cin as u64);
    let res = sum as u32;
    let carry = (sum >> 32) != 0;
    let overflow = ((!(x ^ y)) & (x ^ res) & 0x8000_0000) != 0;
    (res, carry, overflow)
}

/// Generates a 32-bit `PowerPC` rotate mask with 1s from MSB-0 bit `mb` through `me`.
///
/// Wraps around through bit 31 and bit 0 when `mb > me` (`MPCFPE32B §4.2.1.4`).
#[inline]
const fn rotate_mask(mb: u32, me: u32) -> u32 {
    let m_begin = 0xFFFF_FFFFu32 >> mb;
    let m_end = 0xFFFF_FFFFu32 << (31 - me);
    if mb <= me {
        m_begin & m_end
    } else {
        m_begin | m_end
    }
}

#[inline]
fn set_cmp_cr(state: &mut Ppc32State, crfd: u8, ord: Ordering) {
    let mut nib = match ord {
        Ordering::Less => 0b1000,
        Ordering::Greater => 0b0100,
        Ordering::Equal => 0b0010,
    };
    if (state.xer & XER_SO) != 0 {
        nib |= 0b0001;
    }
    set_cr_field(state, crfd, nib);
}

#[inline]
fn exec_logic_reg(state: &mut Ppc32State, insn: Insn, f: fn(u32, u32) -> u32) -> ExecOutcome {
    let res = f(state.gpr[insn.rs()], state.gpr[insn.rb()]);
    state.gpr[insn.ra()] = res;
    if insn.rc() {
        update_cr0(state, res);
    }
    next_one()
}

#[inline]
fn exec_sra(state: &mut Ppc32State, insn: Insn, sh: u32) {
    let src = state.gpr[insn.rs()];
    let neg = (src as i32) < 0;
    let (res, carry) = if sh == 0 {
        (src, false)
    } else if sh >= 32 {
        (if neg { 0xFFFF_FFFF } else { 0 }, neg)
    } else {
        let shifted = ((src as i32) >> sh) as u32;
        let lost_ones = (src & ((1u32 << sh) - 1)) != 0;
        (shifted, neg && lost_ones)
    };
    state.gpr[insn.ra()] = res;
    set_xer_ca(state, carry);
    if insn.rc() {
        update_cr0(state, res);
    }
}

#[cfg(test)]
mod tests {
    use rustyppc_core::addr::PhysAddr;
    use rustyppc_core::bus::{BusFault, BusResult, MemoryBus};

    use crate::ppc::exec::{XER_CA, XER_OV, XER_SO, cr_field, execute};
    use crate::ppc::insn::Insn;
    use crate::ppc::mpc750;
    use crate::ppc::state::Ppc32State;

    struct NoopBus;

    impl MemoryBus for NoopBus {
        fn read_u8(&mut self, _addr: PhysAddr) -> BusResult<u8> {
            Err(BusFault::Unmapped)
        }
        fn read_u16(&mut self, _addr: PhysAddr) -> BusResult<u16> {
            Err(BusFault::Unmapped)
        }
        fn read_u32(&mut self, _addr: PhysAddr) -> BusResult<u32> {
            Err(BusFault::Unmapped)
        }
        fn read_u64(&mut self, _addr: PhysAddr) -> BusResult<u64> {
            Err(BusFault::Unmapped)
        }
        fn write_u8(&mut self, _addr: PhysAddr, _val: u8) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u16(&mut self, _addr: PhysAddr, _val: u16) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u32(&mut self, _addr: PhysAddr, _val: u32) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
        fn write_u64(&mut self, _addr: PhysAddr, _val: u64) -> BusResult<()> {
            Err(BusFault::Unmapped)
        }
    }

    fn enc_d(opcd: u32, a: u32, b: u32, imm: u16) -> Insn {
        Insn((opcd << 26) | (a << 21) | (b << 16) | u32::from(imm))
    }

    fn enc_m(opcd: u32, rs: u32, ra: u32, sh_or_rb: u32, mb: u32, me: u32, rc: bool) -> Insn {
        Insn(
            (opcd << 26)
                | (rs << 21)
                | (ra << 16)
                | (sh_or_rb << 11)
                | (mb << 6)
                | (me << 1)
                | u32::from(rc),
        )
    }

    fn enc_x31(a: u32, b: u32, c: u32, xo10: u32, rc: bool) -> Insn {
        Insn((31 << 26) | (a << 21) | (b << 16) | (c << 11) | (xo10 << 1) | u32::from(rc))
    }

    fn enc_xo(rd: u32, ra: u32, rb: u32, xo9: u32, oe: bool, rc: bool) -> Insn {
        Insn(
            (31 << 26)
                | (rd << 21)
                | (ra << 16)
                | (rb << 11)
                | (u32::from(oe) << 10)
                | (xo9 << 1)
                | u32::from(rc),
        )
    }

    #[test]
    fn addi_addis_multiprecision_add_sub_and_oe_rc_ordering() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        // addi r3, 0, -16 (li) and addis r4, 0, 0x1234 (lis) ignore GPR[0].
        state.gpr[0] = 0xDEAD_BEEF;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(14, 3, 0, (-16i16) as u16),
            &mut bus,
        );
        assert_eq!(state.gpr[3], 0xFFFF_FFF0);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(15, 4, 0, 0x1234),
            &mut bus,
        );
        assert_eq!(state.gpr[4], 0x1234_0000);

        // 64-bit add: (0x0000_0001_FFFF_FFFE + 0x0000_0002_0000_0005) = 0x0000_0004_0000_0003.
        state.gpr[1] = 0x0000_0001;
        state.gpr[2] = 0xFFFF_FFFE;
        state.gpr[5] = 0x0000_0002;
        state.gpr[6] = 0x0000_0005;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(7, 2, 6, 10, false, false),
            &mut bus,
        ); // addc
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(8, 1, 5, 138, false, false),
            &mut bus,
        ); // adde
        assert_eq!(state.gpr[7], 0x0000_0003);
        assert_eq!(state.gpr[8], 0x0000_0004);
        assert_eq!(state.xer & XER_CA, 0);

        // 64-bit sub: 0x0000_0002_0000_0001 - 0x0000_0000_0000_0005 = 0x0000_0001_FFFF_FFFC.
        state.gpr[1] = 0x0000_0000;
        state.gpr[2] = 0x0000_0005;
        state.gpr[5] = 0x0000_0002;
        state.gpr[6] = 0x0000_0001;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(7, 2, 6, 8, false, false),
            &mut bus,
        ); // subfc
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(8, 1, 5, 136, false, false),
            &mut bus,
        ); // subfe
        assert_eq!(state.gpr[7], 0xFFFF_FFFC);
        assert_eq!(state.gpr[8], 0x0000_0001);
        assert_ne!(state.xer & XER_CA, 0);

        // subfic r9, r2, 3 -> 3 - 5 = -2, CA = 0.
        execute(&mut state, &mpc750::PROFILE, 0, enc_d(8, 9, 2, 3), &mut bus);
        assert_eq!(state.gpr[9], (-2i32) as u32);
        assert_eq!(state.xer & XER_CA, 0);

        // addo. 0x7FFF_FFFF + 1 -> 0x8000_0000: OV=1, SO=1, and CR0 sees LT|SO immediately!
        state.xer = 0;
        state.cr = 0;
        state.gpr[10] = 0x7FFF_FFFF;
        state.gpr[11] = 1;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(12, 10, 11, 266, true, true),
            &mut bus,
        );
        assert_eq!(state.gpr[12], 0x8000_0000);
        assert_ne!(state.xer & XER_OV, 0);
        assert_ne!(state.xer & XER_SO, 0);
        assert_eq!(cr_field(state.cr, 0), 0b1001); // LT | SO

        // nego. on i32::MIN overflows and stays i32::MIN; nego. on 5 clears OV but keeps SO.
        state.gpr[13] = 5;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(14, 13, 0, 104, true, true),
            &mut bus,
        );
        assert_eq!(state.gpr[14], (-5i32) as u32);
        assert_eq!(state.xer & XER_OV, 0);
        assert_ne!(state.xer & XER_SO, 0);

        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(15, 12, 0, 104, true, false),
            &mut bus,
        );
        assert_eq!(state.gpr[15], 0x8000_0000);
        assert_ne!(state.xer & XER_OV, 0);

        // addic. sets CA and CR0; addme/subfze/subfme exercise carry propagation.
        state.xer = 0;
        state.gpr[16] = 0xFFFF_FFFF;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(13, 17, 16, 1),
            &mut bus,
        ); // addic.
        assert_eq!(state.gpr[17], 0);
        assert_ne!(state.xer & XER_CA, 0);
        assert_eq!(cr_field(state.cr, 0), 0b0010); // EQ

        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(18, 17, 0, 234, false, false),
            &mut bus,
        ); // addme (0 + -1 + 1 = 0, CA=1)
        assert_eq!(state.gpr[18], 0);
        assert_ne!(state.xer & XER_CA, 0);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(19, 17, 0, 200, false, false),
            &mut bus,
        ); // subfze (!0 + 0 + 1 = 0, CA=1)
        assert_eq!(state.gpr[19], 0);
        assert_ne!(state.xer & XER_CA, 0);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(20, 17, 0, 232, false, false),
            &mut bus,
        ); // subfme (!0 + -1 + 1 = -1, CA=1)
        assert_eq!(state.gpr[20], 0xFFFF_FFFF);
        assert_ne!(state.xer & XER_CA, 0);
    }

    #[test]
    fn multiply_and_divide_including_overflow_and_zero_edges() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        // mulli: -7 * 6 = -42
        state.gpr[3] = (-7i32) as u32;
        execute(&mut state, &mpc750::PROFILE, 0, enc_d(7, 4, 3, 6), &mut bus);
        assert_eq!(state.gpr[4], (-42i32) as u32);

        // mulhw / mulhwu: (-2) * 3 -> signed high = -1, unsigned (0xFFFF_FFFE * 3) high = 2.
        state.gpr[3] = (-2i32) as u32;
        state.gpr[4] = 3;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(5, 3, 4, 75, false),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(6, 3, 4, 11, false),
            &mut bus,
        );
        assert_eq!(state.gpr[5], 0xFFFF_FFFF);
        assert_eq!(state.gpr[6], 2);

        // mullwo detects 32-bit signed overflow.
        state.xer = 0;
        state.gpr[3] = 0x1_0000;
        state.gpr[4] = 0x1_0000;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(5, 3, 4, 235, true, false),
            &mut bus,
        );
        assert_eq!(state.gpr[5], 0);
        assert_ne!(state.xer & XER_OV, 0);

        // divw / divwu normal cases.
        state.xer = 0;
        state.gpr[3] = (-25i32) as u32;
        state.gpr[4] = 4;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(5, 3, 4, 491, true, false),
            &mut bus,
        );
        assert_eq!(state.gpr[5], (-6i32) as u32);
        assert_eq!(state.xer & XER_OV, 0);

        state.gpr[3] = 0xFFFF_FFFE;
        state.gpr[4] = 2;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(6, 3, 4, 459, true, false),
            &mut bus,
        );
        assert_eq!(state.gpr[6], 0x7FFF_FFFF);
        assert_eq!(state.xer & XER_OV, 0);

        // divwo on i32::MIN / -1 and divwuo on x / 0 never panic and set OV/SO.
        state.gpr[3] = 0x8000_0000;
        state.gpr[4] = 0xFFFF_FFFF;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(7, 3, 4, 491, true, false),
            &mut bus,
        );
        assert_ne!(state.xer & XER_OV, 0);

        state.xer = 0;
        state.gpr[4] = 0;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(8, 3, 4, 459, true, false),
            &mut bus,
        );
        assert_ne!(state.xer & XER_OV, 0);
        assert_ne!(state.xer & XER_SO, 0);
    }

    #[test]
    fn compare_signed_and_unsigned_with_xer_so() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        state.xer = XER_SO;
        state.gpr[3] = 0xFFFF_FFFF; // -1 signed, max unsigned
        state.gpr[4] = 1;

        // cmp cr2, r3, r4 -> LT | SO
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(2 << 2, 3, 4, 0, false),
            &mut bus,
        );
        assert_eq!(cr_field(state.cr, 2), 0b1001);

        // cmpl cr3, r3, r4 -> GT | SO
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(3 << 2, 3, 4, 32, false),
            &mut bus,
        );
        assert_eq!(cr_field(state.cr, 3), 0b0101);

        // cmpi cr4, r3, -1 -> EQ | SO
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(11, 4 << 2, 3, 0xFFFF),
            &mut bus,
        );
        assert_eq!(cr_field(state.cr, 4), 0b0011);

        // cmpli cr5, r4, 0xFFFF -> LT | SO (zero-extended UIMM)
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(10, 5 << 2, 4, 0xFFFF),
            &mut bus,
        );
        assert_eq!(cr_field(state.cr, 5), 0b1001);
    }

    #[test]
    fn logical_sign_extend_and_cntlzw() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        state.gpr[3] = 0xF0F0_0F0F;
        state.gpr[4] = 0x0FF0_FF00;

        let checks: [(u32, u32); 8] = [
            (28, 0x00F0_0F00),  // and
            (60, 0xF000_000F),  // andc
            (124, 0x000F_00F0), // nor
            (284, 0x00FF_0FF0), // eqv
            (316, 0xFF00_F00F), // xor
            (412, 0xF0FF_0FFF), // orc
            (444, 0xFFF0_FF0F), // or
            (476, 0xFF0F_F0FF), // nand
        ];
        for (xo, expected) in checks {
            execute(
                &mut state,
                &mpc750::PROFILE,
                0,
                enc_x31(3, 5, 4, xo, false),
                &mut bus,
            );
            assert_eq!(state.gpr[5], expected, "xo={xo}");
        }

        // Immediate logical ops: ori, oris, xori, xoris, andi., andis.
        state.gpr[3] = 0x1234_5678;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(24, 3, 6, 0x00FF),
            &mut bus,
        );
        assert_eq!(state.gpr[6], 0x1234_56FF);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(25, 3, 6, 0x0F00),
            &mut bus,
        );
        assert_eq!(state.gpr[6], 0x1F34_5678);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(26, 3, 6, 0xFFFF),
            &mut bus,
        );
        assert_eq!(state.gpr[6], 0x1234_A987);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(27, 3, 6, 0xFFFF),
            &mut bus,
        );
        assert_eq!(state.gpr[6], 0xEDCB_5678);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(28, 3, 6, 0x0000),
            &mut bus,
        );
        assert_eq!(state.gpr[6], 0);
        assert_eq!(cr_field(state.cr, 0), 0b0010); // EQ
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(29, 3, 6, 0x1000),
            &mut bus,
        );
        assert_eq!(state.gpr[6], 0x1000_0000);
        assert_eq!(cr_field(state.cr, 0), 0b0100); // GT

        // extsb / extsh / cntlzw
        state.gpr[3] = 0x0000_0080;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(3, 7, 0, 954, false),
            &mut bus,
        );
        assert_eq!(state.gpr[7], 0xFFFF_FF80);
        state.gpr[3] = 0x0000_8001;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(3, 7, 0, 922, false),
            &mut bus,
        );
        assert_eq!(state.gpr[7], 0xFFFF_8001);

        state.gpr[3] = 0;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(3, 7, 0, 26, true),
            &mut bus,
        );
        assert_eq!(state.gpr[7], 32);
        assert_eq!(cr_field(state.cr, 0), 0b0100); // GT
        state.gpr[3] = 0x8000_0000;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(3, 7, 0, 26, true),
            &mut bus,
        );
        assert_eq!(state.gpr[7], 0);
        assert_eq!(cr_field(state.cr, 0), 0b0010); // EQ
    }

    #[test]
    fn shifts_sraw_carry_and_wraparound_rotates() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = NoopBus;

        // slw / srw with shift >= 32 (bit 5 of rB set) produce 0.
        state.gpr[3] = 0x8000_0001;
        state.gpr[4] = 32;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(3, 5, 4, 24, false),
            &mut bus,
        );
        assert_eq!(state.gpr[5], 0);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(3, 5, 4, 536, false),
            &mut bus,
        );
        assert_eq!(state.gpr[5], 0);

        // sraw with shift = 32 on negative input -> -1 with CA = 1.
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(3, 5, 4, 792, false),
            &mut bus,
        );
        assert_eq!(state.gpr[5], 0xFFFF_FFFF);
        assert_ne!(state.xer & XER_CA, 0);

        // srawi SH=0 clears CA even for negative input.
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(3, 5, 0, 824, false),
            &mut bus,
        );
        assert_eq!(state.gpr[5], 0x8000_0001);
        assert_eq!(state.xer & XER_CA, 0);

        // Classic PowerPC idiom: srawi + addze computes truncating signed (-5) / 4 = -1.
        state.gpr[3] = (-5i32) as u32;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x31(3, 5, 2, 824, false),
            &mut bus,
        ); // -5 >> 2 = -2, CA = 1
        assert_eq!(state.gpr[5], (-2i32) as u32);
        assert_ne!(state.xer & XER_CA, 0);
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_xo(6, 5, 0, 202, false, false),
            &mut bus,
        ); // addze -> -1
        assert_eq!(state.gpr[6], (-1i32) as u32);

        // rlwinm with MB <= ME: extract byte 1 (bits 8..=15) right-justified (SH=16, MB=24, ME=31).
        state.gpr[3] = 0x1234_5678;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_m(21, 3, 7, 16, 24, 31, false),
            &mut bus,
        );
        assert_eq!(state.gpr[7], 0x0000_0034);

        // rlwinm with wrap-around MB > ME (MB=28, ME=3 -> mask 0xF000_000F).
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_m(21, 3, 7, 0, 28, 3, false),
            &mut bus,
        );
        assert_eq!(state.gpr[7], 0x1000_0008);

        // rlwimi inserts rotated field into rA without disturbing unmasked bits.
        state.gpr[8] = 0xAAAA_AAAA;
        state.gpr[3] = 0x0000_0055;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_m(20, 3, 8, 16, 8, 15, false),
            &mut bus,
        );
        assert_eq!(state.gpr[8], 0xAA55_AAAA);

        // rlwnm rotates by low 5 bits of rB (36 & 31 = 4) and masks 0..=31.
        state.gpr[3] = 0x1234_5678;
        state.gpr[9] = 36;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_m(23, 3, 10, 9, 0, 31, false),
            &mut bus,
        );
        assert_eq!(state.gpr[10], 0x2345_6781);
    }
}
