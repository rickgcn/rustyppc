//! 32-bit `PowerPC` floating-point load/store, arithmetic, FMA, compare, move, and `FPSCR`
//! instructions (`MPCFPE32B §4.2.2`, `§8.2`, Opcodes 31, 48–55, 59, 63).

use rustyppc_core::bus::MemoryBus;

use crate::ppc::exception::{Exception, msr, program_srr1};
use crate::ppc::exec::{
    ExecOutcome, alignment_dsisr, load_u32_tlb, load_u64_tlb, set_cr_field, store_u32_tlb,
    store_u64_tlb,
};
use crate::ppc::insn::Insn;
use crate::ppc::profile::{IsaFeatures, Ppc32Profile};
use crate::ppc::state::Ppc32State;
use crate::ppc::tlb::SoftTlb;
use crate::softfloat::{self, FpFlags, FpResult, Precision, RoundCfg, RoundMode};

const fn fpscr_bit(msb0: u32) -> u32 {
    1 << (31 - msb0)
}

const FPSCR_FX: u32 = fpscr_bit(0);
const FPSCR_FEX: u32 = fpscr_bit(1);
const FPSCR_VX: u32 = fpscr_bit(2);
const FPSCR_OX: u32 = fpscr_bit(3);
const FPSCR_UX: u32 = fpscr_bit(4);
const FPSCR_ZX: u32 = fpscr_bit(5);
const FPSCR_XX: u32 = fpscr_bit(6);
const FPSCR_VXSNAN: u32 = fpscr_bit(7);
const FPSCR_VXISI: u32 = fpscr_bit(8);
const FPSCR_VXIDI: u32 = fpscr_bit(9);
const FPSCR_VXZDZ: u32 = fpscr_bit(10);
const FPSCR_VXIMZ: u32 = fpscr_bit(11);
const FPSCR_VXVC: u32 = fpscr_bit(12);
const FPSCR_FR: u32 = fpscr_bit(13);
const FPSCR_FI: u32 = fpscr_bit(14);
const FPSCR_FPRF_SHIFT: u32 = 12;
const FPSCR_FPRF_MASK: u32 = 0x1F << FPSCR_FPRF_SHIFT;
const FPSCR_FPCC_MASK: u32 = 0x0F << FPSCR_FPRF_SHIFT;
const FPSCR_RESERVED: u32 = fpscr_bit(20);
const FPSCR_VXSOFT: u32 = fpscr_bit(21);
const FPSCR_VXSQRT: u32 = fpscr_bit(22);
const FPSCR_VXCVI: u32 = fpscr_bit(23);
const FPSCR_VE: u32 = fpscr_bit(24);
const FPSCR_OE: u32 = fpscr_bit(25);
const FPSCR_UE: u32 = fpscr_bit(26);
const FPSCR_ZE: u32 = fpscr_bit(27);
const FPSCR_XE: u32 = fpscr_bit(28);
const FPSCR_NI: u32 = fpscr_bit(29);

const FPSCR_VX_MASK: u32 = FPSCR_VXSNAN
    | FPSCR_VXISI
    | FPSCR_VXIDI
    | FPSCR_VXZDZ
    | FPSCR_VXIMZ
    | FPSCR_VXVC
    | FPSCR_VXSOFT
    | FPSCR_VXSQRT
    | FPSCR_VXCVI;

const FPSCR_EXCEPTION_BITS: u32 = FPSCR_OX | FPSCR_UX | FPSCR_ZX | FPSCR_XX | FPSCR_VX_MASK;

const FPSCR_READONLY_BITS: u32 = FPSCR_FEX | FPSCR_VX | FPSCR_RESERVED;

const F64_SIGN_MASK: u64 = 1 << 63;
const F64_EXP_MASK: u64 = 0x7FF0_0000_0000_0000;
const F64_FRAC_MASK: u64 = 0x000F_FFFF_FFFF_FFFF;

/// Executes D-form floating-point loads and stores (Opcodes `48..=55`).
pub(crate) fn exec_load_store_d<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> ExecOutcome {
    if let Some(exc) = check_fp_available(state, pc) {
        return exc;
    }

    let opcd = insn.opcd();
    let update = matches!(opcd, 49 | 51 | 53 | 55);
    let base = if !update && insn.ra() == 0 {
        0
    } else {
        state.gpr[insn.ra()]
    };
    let ea = base.wrapping_add(insn.simm() as u32);

    // MPC750UM §4.5.6: all floating-point loads and stores require at least word alignment.
    if (ea & 3) != 0 {
        return alignment_exc(ea, insn, pc);
    }

    let res = match opcd {
        // lfs / lfsu
        48 | 49 => load_u32_tlb(state, profile, ea, bus, tlb).map(|w| {
            state.fpr[insn.rd()] = softfloat::f32_to_f64_load(w);
        }),
        // lfd / lfdu
        50 | 51 => load_u64_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.fpr[insn.rd()] = v;
        }),
        // stfs / stfsu
        52 | 53 => {
            let w = softfloat::f64_to_f32_store(state.fpr[insn.rs()]);
            store_u32_tlb(state, profile, ea, w, bus, tlb)
        }
        // stfd / stfdu
        54 | 55 => store_u64_tlb(state, profile, ea, state.fpr[insn.rs()], bus, tlb),
        _ => unreachable!(),
    };

    match res {
        Ok(()) => {
            if update {
                state.gpr[insn.ra()] = ea;
            }
            next_one()
        }
        Err(exc) => ExecOutcome::Exception { exc, resume_pc: pc },
    }
}

/// Dispatches indexed floating-point loads and stores under Opcode 31.
pub(crate) fn try_exec_opcode_31<B: MemoryBus>(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
    bus: &mut B,
    tlb: &mut SoftTlb,
) -> Option<ExecOutcome> {
    let xo = insn.xo10();
    match xo {
        535 | 567 | 599 | 631 | 663 | 695 | 727 | 759 => {}
        983 if profile.isa.contains(IsaFeatures::GRAPHICS_OPT) => {}
        _ => return None,
    }

    if let Some(exc) = check_fp_available(state, pc) {
        return Some(exc);
    }

    let update = matches!(xo, 567 | 631 | 695 | 759);
    let base = if !update && insn.ra() == 0 {
        0
    } else {
        state.gpr[insn.ra()]
    };
    let ea = base.wrapping_add(state.gpr[insn.rb()]);

    if (ea & 3) != 0 {
        return Some(alignment_exc(ea, insn, pc));
    }

    let res = match xo {
        // lfsx / lfsux
        535 | 567 => load_u32_tlb(state, profile, ea, bus, tlb).map(|w| {
            state.fpr[insn.rd()] = softfloat::f32_to_f64_load(w);
        }),
        // lfdx / lfdux
        599 | 631 => load_u64_tlb(state, profile, ea, bus, tlb).map(|v| {
            state.fpr[insn.rd()] = v;
        }),
        // stfsx / stfsux
        663 | 695 => {
            let w = softfloat::f64_to_f32_store(state.fpr[insn.rs()]);
            store_u32_tlb(state, profile, ea, w, bus, tlb)
        }
        // stfdx / stfdux
        727 | 759 => store_u64_tlb(state, profile, ea, state.fpr[insn.rs()], bus, tlb),
        // stfiwx (optional graphics group)
        983 => store_u32_tlb(state, profile, ea, state.fpr[insn.rs()] as u32, bus, tlb),
        _ => unreachable!(),
    };

    Some(match res {
        Ok(()) => {
            if update {
                state.gpr[insn.ra()] = ea;
            }
            next_one()
        }
        Err(exc) => ExecOutcome::Exception { exc, resume_pc: pc },
    })
}

/// Executes single-precision floating-point arithmetic instructions (Opcode 59).
pub(crate) fn exec_opcode_59(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
) -> ExecOutcome {
    let xo5 = insn.xo5();
    let supported = match xo5 {
        18 | 20 | 21 | 25 | 28 | 29 | 30 | 31 => true,
        22 => profile.isa.contains(IsaFeatures::FSQRT),
        24 => profile.isa.contains(IsaFeatures::GRAPHICS_OPT),
        _ => false,
    };
    if !supported {
        return illegal_insn(pc);
    }
    if let Some(exc) = check_fp_available(state, pc) {
        return exc;
    }

    let cfg = round_cfg(state.fpscr, Precision::Single);
    let a = state.fpr[insn.ra()];
    let b = state.fpr[insn.rb()];
    let c = state.fpr[insn.frc()];

    let res = match xo5 {
        // fdivs
        18 => softfloat::div(a, b, cfg),
        // fsubs
        20 => softfloat::sub(a, b, cfg),
        // fadds
        21 => softfloat::add(a, b, cfg),
        // fsqrts
        22 => softfloat::sqrt(b, cfg),
        // fres (single-precision reciprocal estimate; clears FR/FI, no OX/UX/XX)
        24 => exec_fres(b, cfg),
        // fmuls
        25 => softfloat::mul(a, c, cfg),
        // fmsubs
        28 => softfloat::fma(a, c, b, true, false, cfg),
        // fmadds
        29 => softfloat::fma(a, c, b, false, false, cfg),
        // fnmsubs
        30 => softfloat::fma(a, c, b, true, true, cfg),
        // fnmadds
        31 => softfloat::fma(a, c, b, false, true, cfg),
        _ => unreachable!(),
    };

    retire_fp_arith(state, insn, pc, res, true)
}

/// Executes double-precision arithmetic, move, compare, conversion, and `FPSCR` instructions
/// (Opcode 63).
pub(crate) fn exec_opcode_63(
    state: &mut Ppc32State,
    profile: &Ppc32Profile,
    pc: u32,
    insn: Insn,
) -> ExecOutcome {
    // 1. A-form instructions (5-bit extended opcode).
    let xo5 = insn.xo5();
    match xo5 {
        18 | 20 | 21 | 25 | 28 | 29 | 30 | 31 => {
            if let Some(exc) = check_fp_available(state, pc) {
                return exc;
            }
            let cfg = round_cfg(state.fpscr, Precision::Double);
            let a = state.fpr[insn.ra()];
            let b = state.fpr[insn.rb()];
            let c = state.fpr[insn.frc()];
            let res = match xo5 {
                18 => softfloat::div(a, b, cfg),
                20 => softfloat::sub(a, b, cfg),
                21 => softfloat::add(a, b, cfg),
                25 => softfloat::mul(a, c, cfg),
                28 => softfloat::fma(a, c, b, true, false, cfg),
                29 => softfloat::fma(a, c, b, false, false, cfg),
                30 => softfloat::fma(a, c, b, true, true, cfg),
                31 => softfloat::fma(a, c, b, false, true, cfg),
                _ => unreachable!(),
            };
            return retire_fp_arith(state, insn, pc, res, true);
        }
        22 if profile.isa.contains(IsaFeatures::FSQRT) => {
            if let Some(exc) = check_fp_available(state, pc) {
                return exc;
            }
            let cfg = round_cfg(state.fpscr, Precision::Double);
            let res = softfloat::sqrt(state.fpr[insn.rb()], cfg);
            return retire_fp_arith(state, insn, pc, res, true);
        }
        23 if profile.isa.contains(IsaFeatures::GRAPHICS_OPT) => {
            if let Some(exc) = check_fp_available(state, pc) {
                return exc;
            }
            // fsel: if frA >= 0.0 (including -0.0, excluding NaN) select frC else frB.
            let a = state.fpr[insn.ra()];
            let ge_zero = !is_nan(a) && ((a & F64_SIGN_MASK) == 0 || (a & !F64_SIGN_MASK) == 0);
            state.fpr[insn.rd()] = if ge_zero {
                state.fpr[insn.frc()]
            } else {
                state.fpr[insn.rb()]
            };
            if insn.rc() {
                update_cr1(state);
            }
            return next_one();
        }
        26 if profile.isa.contains(IsaFeatures::GRAPHICS_OPT) => {
            if let Some(exc) = check_fp_available(state, pc) {
                return exc;
            }
            let cfg = round_cfg(state.fpscr, Precision::Double);
            let res = exec_frsqrte(state.fpr[insn.rb()], cfg);
            return retire_fp_arith(state, insn, pc, res, true);
        }
        _ => {}
    }

    // 2. X / XFL-form instructions (10-bit extended opcode).
    let xo10 = insn.xo10();
    let valid_x = matches!(
        xo10,
        0 | 12 | 14 | 15 | 32 | 38 | 40 | 64 | 70 | 72 | 134 | 136 | 264 | 583 | 711
    );
    if !valid_x {
        return illegal_insn(pc);
    }
    if let Some(exc) = check_fp_available(state, pc) {
        return exc;
    }

    match xo10 {
        // fcmpu / fcmpo
        0 | 32 => exec_fcmp(state, insn, pc, xo10 == 32),
        // frsp frD, frB
        12 => {
            let cfg = round_cfg(state.fpscr, Precision::Single);
            let res = softfloat::frsp(state.fpr[insn.rb()], cfg);
            retire_fp_arith(state, insn, pc, res, true)
        }
        // fctiw / fctiwz frD, frB
        14 | 15 => {
            let mode = if xo10 == 15 {
                RoundMode::TowardZero
            } else {
                RoundMode::from_fpscr(state.fpscr)
            };
            let res = softfloat::to_i32(state.fpr[insn.rb()], mode);
            let wide = FpResult {
                value: u64::from(res.value),
                flags: res.flags,
                invalid_op: res.invalid_op,
                zero_div: false,
            };
            // fctiw/fctiwz leave FPRF undefined; do not overwrite FPRF.
            retire_fp_arith(state, insn, pc, wide, false)
        }
        // mtfsb1 crbD
        38 => {
            let bit = fpscr_bit(u32::from(insn.crbd()));
            if (bit & FPSCR_READONLY_BITS) == 0 {
                let was_zero = (state.fpscr & bit) == 0;
                state.fpscr |= bit;
                if was_zero && (bit & FPSCR_EXCEPTION_BITS) != 0 {
                    state.fpscr |= FPSCR_FX;
                }
                state.fpscr = recompute_fpscr(state.fpscr);
            }
            if insn.rc() {
                update_cr1(state);
            }
            maybe_fp_trap(state, pc)
        }
        // fneg frD, frB
        40 => {
            state.fpr[insn.rd()] = state.fpr[insn.rb()] ^ F64_SIGN_MASK;
            if insn.rc() {
                update_cr1(state);
            }
            next_one()
        }
        // mcrfs crfD, crfS
        64 => {
            let shift = 28 - (u32::from(insn.crfs()) * 4);
            let nib = (state.fpscr >> shift) & 0xF;
            set_cr_field(state, insn.crfd(), nib);
            let field_mask = 0xF << shift;
            let clearable = FPSCR_FX | FPSCR_EXCEPTION_BITS;
            state.fpscr &= !(field_mask & clearable);
            state.fpscr = recompute_fpscr(state.fpscr);
            next_one()
        }
        // mtfsb0 crbD
        70 => {
            let bit = fpscr_bit(u32::from(insn.crbd()));
            if (bit & FPSCR_READONLY_BITS) == 0 {
                state.fpscr &= !bit;
                state.fpscr = recompute_fpscr(state.fpscr);
            }
            if insn.rc() {
                update_cr1(state);
            }
            next_one()
        }
        // fmr frD, frB
        72 => {
            state.fpr[insn.rd()] = state.fpr[insn.rb()];
            if insn.rc() {
                update_cr1(state);
            }
            next_one()
        }
        // mtfsfi crfD, IMM
        134 => {
            let imm = (insn.0 >> 12) & 0xF;
            let shift = 28 - (u32::from(insn.crfd()) * 4);
            let writable = (0xF << shift) & !FPSCR_READONLY_BITS;
            state.fpscr = (state.fpscr & !writable) | ((imm << shift) & writable);
            state.fpscr = recompute_fpscr(state.fpscr);
            if insn.rc() {
                update_cr1(state);
            }
            maybe_fp_trap(state, pc)
        }
        // fnabs frD, frB
        136 => {
            state.fpr[insn.rd()] = state.fpr[insn.rb()] | F64_SIGN_MASK;
            if insn.rc() {
                update_cr1(state);
            }
            next_one()
        }
        // fabs frD, frB
        264 => {
            state.fpr[insn.rd()] = state.fpr[insn.rb()] & !F64_SIGN_MASK;
            if insn.rc() {
                update_cr1(state);
            }
            next_one()
        }
        // mffs frD
        583 => {
            state.fpr[insn.rd()] = u64::from(state.fpscr);
            if insn.rc() {
                update_cr1(state);
            }
            next_one()
        }
        // mtfsf FM, frB
        711 => {
            let fm = ((insn.0 >> 17) & 0xFF) as u8;
            let mut mask = 0u32;
            for i in 0..8u32 {
                if (fm & (0x80 >> i)) != 0 {
                    mask |= 0xF << (28 - i * 4);
                }
            }
            let writable = mask & !FPSCR_READONLY_BITS;
            let val = state.fpr[insn.rb()] as u32;
            state.fpscr = (state.fpscr & !writable) | (val & writable);
            state.fpscr = recompute_fpscr(state.fpscr);
            if insn.rc() {
                update_cr1(state);
            }
            maybe_fp_trap(state, pc)
        }
        _ => unreachable!(),
    }
}

fn exec_fcmp(state: &mut Ppc32State, insn: Insn, pc: u32, ordered: bool) -> ExecOutcome {
    let a = state.fpr[insn.ra()];
    let b = state.fpr[insn.rb()];
    let a_nan = is_nan(a);
    let b_nan = is_nan(b);
    let any_snan = is_snan(a) || is_snan(b);

    let fpcc = if a_nan || b_nan {
        let mut new_exc = 0u32;
        if any_snan {
            new_exc |= FPSCR_VXSNAN;
        }
        if ordered && (!any_snan || (state.fpscr & FPSCR_VE) == 0) {
            new_exc |= FPSCR_VXVC;
        }
        apply_fpscr_exceptions(state, new_exc);
        0b0001u32 // FU
    } else {
        let fa = f64::from_bits(a);
        let fb = f64::from_bits(b);
        if fa < fb {
            0b1000 // FL
        } else if fa > fb {
            0b0100 // FG
        } else {
            0b0010 // FE
        }
    };

    state.fpscr = (state.fpscr & !FPSCR_FPCC_MASK) | (fpcc << FPSCR_FPRF_SHIFT);
    set_cr_field(state, insn.crfd(), fpcc);
    maybe_fp_trap(state, pc)
}

fn exec_fres(b: u64, cfg: RoundCfg) -> FpResult<u64> {
    let mut no_trap = cfg;
    no_trap.oe = false;
    no_trap.ue = false;
    let mut res = softfloat::div(1.0f64.to_bits(), b, no_trap);
    res.flags.fr = false;
    res.flags.fi = false;
    res.flags.ox = false;
    res.flags.ux = false;
    res
}

fn exec_frsqrte(b: u64, cfg: RoundCfg) -> FpResult<u64> {
    let mut no_trap = cfg;
    no_trap.oe = false;
    no_trap.ue = false;
    // Handle ±0 directly so sign is preserved (±Inf with ZX=1 per MPCFPE32B p.399).
    if (b & !F64_SIGN_MASK) == 0 {
        let mut res = softfloat::div(1.0f64.to_bits(), b, no_trap);
        res.flags.fr = false;
        res.flags.fi = false;
        return res;
    }
    let root = softfloat::sqrt(b, no_trap);
    if root.invalid_op || is_nan(root.value) {
        let mut res = root;
        res.flags.fr = false;
        res.flags.fi = false;
        return res;
    }
    let mut res = softfloat::div(1.0f64.to_bits(), root.value, no_trap);
    res.flags.fr = false;
    res.flags.fi = false;
    res.flags.ox = false;
    res.flags.ux = false;
    res
}

/// Applies softfloat flags into `FPSCR`, writes `frD`/`FPRF` unless suppressed by an enabled
/// invalid/zero-divide trap, updates `CR1` if `Rc = 1`, and checks `MSR[FE0/FE1]`.
fn retire_fp_arith(
    state: &mut Ppc32State,
    insn: Insn,
    pc: u32,
    res: FpResult<u64>,
    set_fprf: bool,
) -> ExecOutcome {
    let suppressed = (res.invalid_op && (state.fpscr & FPSCR_VE) != 0)
        || (res.zero_div && (state.fpscr & FPSCR_ZE) != 0);

    let exc_bits = flags_to_fpscr_exceptions(res.flags);
    apply_fpscr_exceptions(state, exc_bits);

    state.fpscr &= !(FPSCR_FR | FPSCR_FI);
    if res.flags.fr {
        state.fpscr |= FPSCR_FR;
    }
    if res.flags.fi {
        state.fpscr |= FPSCR_FI;
    }

    if !suppressed {
        state.fpr[insn.rd()] = res.value;
        if set_fprf {
            let fprf = compute_fprf(res.value);
            state.fpscr = (state.fpscr & !FPSCR_FPRF_MASK) | (fprf << FPSCR_FPRF_SHIFT);
        }
    }

    if insn.rc() {
        update_cr1(state);
    }
    maybe_fp_trap(state, pc)
}

#[inline]
const fn flags_to_fpscr_exceptions(f: FpFlags) -> u32 {
    let mut bits = 0u32;
    if f.ox {
        bits |= FPSCR_OX;
    }
    if f.ux {
        bits |= FPSCR_UX;
    }
    if f.zx {
        bits |= FPSCR_ZX;
    }
    if f.fi {
        bits |= FPSCR_XX;
    }
    if f.vx_snan {
        bits |= FPSCR_VXSNAN;
    }
    if f.vx_isi {
        bits |= FPSCR_VXISI;
    }
    if f.vx_idi {
        bits |= FPSCR_VXIDI;
    }
    if f.vx_zdz {
        bits |= FPSCR_VXZDZ;
    }
    if f.vx_imz {
        bits |= FPSCR_VXIMZ;
    }
    if f.vx_sqrt {
        bits |= FPSCR_VXSQRT;
    }
    if f.vx_cvi {
        bits |= FPSCR_VXCVI;
    }
    bits
}

#[inline]
fn apply_fpscr_exceptions(state: &mut Ppc32State, new_bits: u32) {
    let newly_set = new_bits & !state.fpscr;
    state.fpscr |= new_bits;
    if newly_set != 0 {
        state.fpscr |= FPSCR_FX;
    }
    state.fpscr = recompute_fpscr(state.fpscr);
}

#[inline]
const fn recompute_fpscr(mut fpscr: u32) -> u32 {
    fpscr &= !FPSCR_READONLY_BITS;
    let vx = (fpscr & FPSCR_VX_MASK) != 0;
    if vx {
        fpscr |= FPSCR_VX;
    }
    let fex = (vx && (fpscr & FPSCR_VE) != 0)
        || ((fpscr & FPSCR_OX) != 0 && (fpscr & FPSCR_OE) != 0)
        || ((fpscr & FPSCR_UX) != 0 && (fpscr & FPSCR_UE) != 0)
        || ((fpscr & FPSCR_ZX) != 0 && (fpscr & FPSCR_ZE) != 0)
        || ((fpscr & FPSCR_XX) != 0 && (fpscr & FPSCR_XE) != 0);
    if fex {
        fpscr |= FPSCR_FEX;
    }
    fpscr
}

/// Computes `FPSCR[FPRF]` (5 bits: `C | FL | FG | FE | FU`) per `MPCFPE32B Table 2-5`.
#[inline]
const fn compute_fprf(bits: u64) -> u32 {
    let sign = (bits & F64_SIGN_MASK) != 0;
    let exp = bits & F64_EXP_MASK;
    let frac = bits & F64_FRAC_MASK;
    if exp == F64_EXP_MASK {
        if frac != 0 {
            0b10001 // QNaN
        } else if sign {
            0b01001 // -Infinity
        } else {
            0b00101 // +Infinity
        }
    } else if exp == 0 {
        if frac == 0 {
            if sign { 0b10010 } else { 0b00010 } // -0.0 / +0.0
        } else if sign {
            0b11000 // -Denormalized
        } else {
            0b10100 // +Denormalized
        }
    } else if sign {
        0b01000 // -Normalized
    } else {
        0b00100 // +Normalized
    }
}

#[inline]
const fn round_cfg(fpscr: u32, precision: Precision) -> RoundCfg {
    RoundCfg {
        mode: RoundMode::from_fpscr(fpscr),
        precision,
        oe: (fpscr & FPSCR_OE) != 0,
        ue: (fpscr & FPSCR_UE) != 0,
        non_ieee: (fpscr & FPSCR_NI) != 0,
    }
}

#[inline]
fn update_cr1(state: &mut Ppc32State) {
    set_cr_field(state, 1, (state.fpscr >> 28) & 0xF);
}

#[inline]
const fn maybe_fp_trap(state: &Ppc32State, pc: u32) -> ExecOutcome {
    if (state.fpscr & FPSCR_FEX) != 0 && (state.msr & (msr::FE0 | msr::FE1)) != 0 {
        ExecOutcome::Exception {
            exc: Exception::Program {
                srr1_flags: program_srr1::FP_ENABLED,
            },
            resume_pc: pc,
        }
    } else {
        next_one()
    }
}

#[inline]
const fn check_fp_available(state: &Ppc32State, pc: u32) -> Option<ExecOutcome> {
    if (state.msr & msr::FP) == 0 {
        Some(ExecOutcome::Exception {
            exc: Exception::FpUnavailable,
            resume_pc: pc,
        })
    } else {
        None
    }
}

#[inline]
const fn is_nan(bits: u64) -> bool {
    (bits & F64_EXP_MASK) == F64_EXP_MASK && (bits & F64_FRAC_MASK) != 0
}

#[inline]
const fn is_snan(bits: u64) -> bool {
    is_nan(bits) && (bits & softfloat::QUIET_BIT) == 0
}

#[inline]
const fn alignment_exc(dar: u32, insn: Insn, pc: u32) -> ExecOutcome {
    ExecOutcome::Exception {
        exc: Exception::Alignment {
            dar,
            dsisr: alignment_dsisr(insn),
        },
        resume_pc: pc,
    }
}

#[inline]
const fn illegal_insn(pc: u32) -> ExecOutcome {
    ExecOutcome::Exception {
        exc: Exception::Program {
            srr1_flags: program_srr1::ILLEGAL,
        },
        resume_pc: pc,
    }
}

#[inline]
const fn next_one() -> ExecOutcome {
    ExecOutcome::Next {
        cycles: 1,
        trace_suppressed: false,
    }
}

#[cfg(test)]
mod tests {
    use rustyppc_core::addr::PhysAddr;
    use rustyppc_core::bus::{BusFault, BusResult, MemoryBus};

    use crate::ppc::exception::{Exception, msr, program_srr1};
    use crate::ppc::exec::{ExecOutcome, cr_field, execute};
    use crate::ppc::insn::Insn;
    use crate::ppc::mpc750;
    use crate::ppc::state::Ppc32State;
    use crate::softfloat;

    use super::*;

    struct RamBus {
        mem: Vec<u8>,
    }

    impl RamBus {
        fn new(size: usize) -> Self {
            Self { mem: vec![0; size] }
        }
    }

    impl MemoryBus for RamBus {
        fn read_u8(&mut self, addr: PhysAddr) -> BusResult<u8> {
            self.mem
                .get(addr.as_u32() as usize)
                .copied()
                .ok_or(BusFault::Unmapped)
        }
        fn read_u16(&mut self, addr: PhysAddr) -> BusResult<u16> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get(off..off + 2).ok_or(BusFault::Unmapped)?;
            Ok(u16::from_be_bytes([s[0], s[1]]))
        }
        fn read_u32(&mut self, addr: PhysAddr) -> BusResult<u32> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get(off..off + 4).ok_or(BusFault::Unmapped)?;
            Ok(u32::from_be_bytes([s[0], s[1], s[2], s[3]]))
        }
        fn read_u64(&mut self, addr: PhysAddr) -> BusResult<u64> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get(off..off + 8).ok_or(BusFault::Unmapped)?;
            Ok(u64::from_be_bytes([
                s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
            ]))
        }
        fn write_u8(&mut self, addr: PhysAddr, val: u8) -> BusResult<()> {
            let slot = self
                .mem
                .get_mut(addr.as_u32() as usize)
                .ok_or(BusFault::Unmapped)?;
            *slot = val;
            Ok(())
        }
        fn write_u16(&mut self, addr: PhysAddr, val: u16) -> BusResult<()> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get_mut(off..off + 2).ok_or(BusFault::Unmapped)?;
            s.copy_from_slice(&val.to_be_bytes());
            Ok(())
        }
        fn write_u32(&mut self, addr: PhysAddr, val: u32) -> BusResult<()> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get_mut(off..off + 4).ok_or(BusFault::Unmapped)?;
            s.copy_from_slice(&val.to_be_bytes());
            Ok(())
        }
        fn write_u64(&mut self, addr: PhysAddr, val: u64) -> BusResult<()> {
            let off = addr.as_u32() as usize;
            let s = self.mem.get_mut(off..off + 8).ok_or(BusFault::Unmapped)?;
            s.copy_from_slice(&val.to_be_bytes());
            Ok(())
        }
    }

    fn enc_d(opcd: u32, reg: u32, ra: u32, d: i16) -> Insn {
        Insn((opcd << 26) | (reg << 21) | (ra << 16) | u32::from(d as u16))
    }

    fn enc_a(opcd: u32, frd: u32, fra: u32, frb: u32, frc: u32, xo5: u32, rc: bool) -> Insn {
        Insn(
            (opcd << 26)
                | (frd << 21)
                | (fra << 16)
                | (frb << 11)
                | (frc << 6)
                | (xo5 << 1)
                | u32::from(rc),
        )
    }

    fn enc_x(opcd: u32, a: u32, b: u32, c: u32, xo10: u32, rc: bool) -> Insn {
        Insn((opcd << 26) | (a << 21) | (b << 16) | (c << 11) | (xo10 << 1) | u32::from(rc))
    }

    #[test]
    fn fp_unavailable_alignment_and_load_store_roundtrip() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = RamBus::new(0x1000);

        // MSR[FP] = 0 -> FpUnavailable on both FP load and FP arithmetic.
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x100,
                enc_d(50, 1, 0, 0x10),
                &mut bus
            ),
            ExecOutcome::Exception {
                exc: Exception::FpUnavailable,
                resume_pc: 0x100,
            }
        );
        // Unimplemented fsqrt on MPC750 raises Program(ILLEGAL) even when MSR[FP]=0.
        assert_eq!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x100,
                enc_a(63, 1, 0, 2, 0, 22, false),
                &mut bus
            ),
            ExecOutcome::Exception {
                exc: Exception::Program {
                    srr1_flags: program_srr1::ILLEGAL,
                },
                resume_pc: 0x100,
            }
        );

        state.msr |= msr::FP;
        state.gpr[3] = 0x100;

        // Non-word-aligned lfd raises Alignment.
        assert!(matches!(
            execute(
                &mut state,
                &mpc750::PROFILE,
                0x100,
                enc_d(50, 1, 3, 2),
                &mut bus
            ),
            ExecOutcome::Exception {
                exc: Exception::Alignment { dar: 0x102, .. },
                ..
            }
        ));

        // 4-byte-aligned (non-8-byte-aligned) stfd + lfd works seamlessly and preserves NaN bits.
        state.fpr[1] = 0x7FF8_0000_DEAD_BEEF;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(54, 1, 3, 4),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(50, 2, 3, 4),
            &mut bus,
        );
        assert_eq!(state.fpr[2], 0x7FF8_0000_DEAD_BEEF);

        // stfs / lfs roundtrip on single-precision float + stfiwx (GRAPHICS_OPT).
        state.fpr[3] = f64::from(1.25f32).to_bits();
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(52, 3, 3, 0x20),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_d(48, 4, 3, 0x20),
            &mut bus,
        );
        assert_eq!(state.fpr[4], state.fpr[3]);

        state.fpr[5] = 0x0000_0000_1234_5678;
        state.gpr[4] = 0x30;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x(31, 5, 3, 4, 983, false),
            &mut bus,
        );
        assert_eq!(
            bus.read_u32(PhysAddr::from_u32(0x130)).unwrap(),
            0x1234_5678
        );
    }

    #[test]
    fn rounding_modes_fma_fnmadd_fctiw_and_fsel_via_instructions() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = RamBus::new(0x100);
        state.msr |= msr::FP;

        // Set FPSCR[RN] = TowardPosInf (0b10) using mtfsfi crf7, 2.
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x(63, 7 << 2, 0, 2 << 1, 134, false),
            &mut bus,
        );
        assert_eq!(state.fpscr & 0x3, 2);

        // fnmadd fr3, fr1, fr2, fr1 with fr1=1.0, fr2=2^-54: rounds UP then negates -> -(1+2^-52).
        state.fpr[1] = 1.0f64.to_bits();
        state.fpr[2] = (1023u64 - 54) << 52;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_a(63, 3, 1, 1, 2, 31, true),
            &mut bus,
        );
        assert_eq!(state.fpr[3], 0xBFF0_0000_0000_0001);
        assert_ne!(state.fpscr & FPSCR_FX, 0);
        assert_ne!(state.fpscr & FPSCR_XX, 0);
        assert_ne!(state.fpscr & FPSCR_FR, 0);
        assert_ne!(state.fpscr & FPSCR_FI, 0);
        assert_eq!((state.fpscr & FPSCR_FPRF_MASK) >> FPSCR_FPRF_SHIFT, 0b01000); // -Normal
        assert_eq!(cr_field(state.cr, 1), 0b1000); // CR1[FX] = 1

        // fctiw honors FPSCR[RN]=TowardPosInf (1.1 -> 2); fctiwz forces TowardZero (1.1 -> 1).
        state.fpr[4] = 1.1f64.to_bits();
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x(63, 5, 0, 4, 14, false),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x(63, 6, 0, 4, 15, false),
            &mut bus,
        );
        assert_eq!(state.fpr[5] as u32, 2);
        assert_eq!(state.fpr[6] as u32, 1);

        // fsel: -0.0 >= 0.0 selects frC; NaN selects frB.
        state.fpr[7] = (-0.0f64).to_bits();
        state.fpr[8] = 10.0f64.to_bits();
        state.fpr[9] = 20.0f64.to_bits();
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_a(63, 10, 7, 8, 9, 23, false),
            &mut bus,
        );
        assert_eq!(state.fpr[10], 20.0f64.to_bits());
        state.fpr[7] = softfloat::DEFAULT_QNAN;
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_a(63, 10, 7, 8, 9, 23, false),
            &mut bus,
        );
        assert_eq!(state.fpr[10], 10.0f64.to_bits());

        // fres / frsqrte (GRAPHICS_OPT).
        state.fpr[11] = 4.0f64.to_bits();
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_a(59, 12, 0, 11, 0, 24, false),
            &mut bus,
        );
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_a(63, 13, 0, 11, 0, 26, false),
            &mut bus,
        );
        assert_eq!(state.fpr[12], 0.25f64.to_bits());
        assert_eq!(state.fpr[13], 0.5f64.to_bits());
    }

    #[test]
    fn compare_fpscr_instructions_and_enabled_fp_program_exception() {
        let mut state = Ppc32State::new(&mpc750::PROFILE, 0);
        let mut bus = RamBus::new(0x100);
        state.msr |= msr::FP;

        // fcmpu with QNaN sets FU only (no VXVC); fcmpo with QNaN sets FU + VXVC + VX + FX.
        state.fpr[1] = softfloat::DEFAULT_QNAN;
        state.fpr[2] = 1.0f64.to_bits();
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x(63, 2 << 2, 1, 2, 0, false),
            &mut bus,
        );
        assert_eq!(cr_field(state.cr, 2), 0b0001);
        assert_eq!(state.fpscr & FPSCR_VXVC, 0);

        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x(63, 3 << 2, 1, 2, 32, false),
            &mut bus,
        );
        assert_eq!(cr_field(state.cr, 3), 0b0001);
        assert_ne!(state.fpscr & FPSCR_VXVC, 0);
        assert_ne!(state.fpscr & FPSCR_VX, 0);
        assert_ne!(state.fpscr & FPSCR_FX, 0);

        // mcrfs cr4, cr3 copies field 3 (bit 12 = VXVC) and clears VXVC -> VX clears too!
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x(63, 4 << 2, 3 << 2, 0, 64, false),
            &mut bus,
        );
        assert_eq!(cr_field(state.cr, 4), 0b1000);
        assert_eq!(state.fpscr & FPSCR_VXVC, 0);
        assert_eq!(state.fpscr & FPSCR_VX, 0);

        // mtfsf cannot forge read-only FEX/VX bits; mffs reads FPSCR.
        state.fpr[3] = 0xFFFF_FFFF;
        // FM = 0xFF -> (0xFF << 17)
        let mtfsf_all = Insn((63 << 26) | (0xFF << 17) | (3 << 11) | (711 << 1));
        execute(&mut state, &mpc750::PROFILE, 0, mtfsf_all, &mut bus);
        assert_eq!(state.fpscr & FPSCR_RESERVED, 0);
        assert_ne!(state.fpscr & FPSCR_FEX, 0); // derived from exception & enable bits!
        execute(
            &mut state,
            &mpc750::PROFILE,
            0,
            enc_x(63, 4, 0, 0, 583, false),
            &mut bus,
        );
        assert_eq!(state.fpr[4] as u32, state.fpscr);

        // Enable ZE + MSR[FE0] and divide by zero -> Program(FP_ENABLED) and frD untouched!
        state.fpscr = FPSCR_ZE;
        state.msr |= msr::FE0;
        state.fpr[5] = 1.0f64.to_bits();
        state.fpr[6] = 0.0f64.to_bits();
        state.fpr[7] = 0x1122_3344_5566_7788;
        let out = execute(
            &mut state,
            &mpc750::PROFILE,
            0x200,
            enc_a(63, 7, 5, 6, 0, 18, false),
            &mut bus,
        );
        assert_eq!(
            out,
            ExecOutcome::Exception {
                exc: Exception::Program {
                    srr1_flags: program_srr1::FP_ENABLED,
                },
                resume_pc: 0x200,
            }
        );
        assert_eq!(state.fpr[7], 0x1122_3344_5566_7788); // suppressed write on enabled ZE trap
        assert_ne!(state.fpscr & FPSCR_ZX, 0);
        assert_ne!(state.fpscr & FPSCR_FEX, 0);
    }
}
