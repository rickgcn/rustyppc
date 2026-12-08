//! Pure-Rust IEEE 754 binary64/binary32 software floating-point kernel shared by `PowerPC` cores
//! (`MPCFPE32B §3.3`, Appendix D).
//!
//! Supports all four `FPSCR[RN]` rounding modes (`NearestEven`, `TowardZero`, `TowardPosInf`,
//! `TowardNegInf`), tininess-before-rounding, single-rounded FMA, `FPSCR[FR]`/`FI` flags,
//! trap-enabled overflow/underflow exponent adjustment, and `PowerPC` NaN propagation without
//! touching host FPU state or external C dependencies.

/// Default quiet NaN generated on invalid operations (`MPCFPE32B §3.3.2`).
pub const DEFAULT_QNAN: u64 = 0x7FF8_0000_0000_0000;
/// Bit 51 (quiet bit) in an IEEE 754 binary64 NaN payload.
pub const QUIET_BIT: u64 = 0x0008_0000_0000_0000;

const F64_SIGN_MASK: u64 = 1 << 63;
const F64_EXP_MASK: u64 = 0x7FF0_0000_0000_0000;
const F64_FRAC_MASK: u64 = 0x000F_FFFF_FFFF_FFFF;
const F64_MAX_FINITE: u64 = 0x7FEF_FFFF_FFFF_FFFF;
/// Largest finite IEEE 754 binary32 (`f32::MAX`) represented in binary64 FPR format.
const F32_MAX_AS_F64: u64 = 0x47EF_FFFF_E000_0000;

/// IEEE 754 / `PowerPC` `FPSCR[RN]` rounding control (`MPCFPE32B Table 2-4`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RoundMode {
    /// `0b00`: Round to nearest, ties to even.
    #[default]
    NearestEven = 0,
    /// `0b01`: Round toward zero (truncate).
    TowardZero = 1,
    /// `0b10`: Round toward +infinity.
    TowardPosInf = 2,
    /// `0b11`: Round toward -infinity.
    TowardNegInf = 3,
}

impl RoundMode {
    #[inline]
    pub const fn from_fpscr(fpscr: u32) -> Self {
        match fpscr & 0x3 {
            0 => Self::NearestEven,
            1 => Self::TowardZero,
            2 => Self::TowardPosInf,
            _ => Self::TowardNegInf,
        }
    }
}

/// Target arithmetic precision (all results are stored in 64-bit `PowerPC` FPR format).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Precision {
    #[default]
    Double,
    Single,
}

/// Rounding and exception-enable configuration snapshot from `FPSCR`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RoundCfg {
    pub mode: RoundMode,
    pub precision: Precision,
    /// `FPSCR[OE]`: overflow trap enabled (adjusts exponent by `-1536` / `-192`).
    pub oe: bool,
    /// `FPSCR[UE]`: underflow trap enabled (adjusts exponent by `+1536` / `+192`).
    pub ue: bool,
    /// `FPSCR[NI]`: non-IEEE mode (flushes disabled-underflow subnormals to signed zero).
    pub non_ieee: bool,
}

/// Per-operation floating-point status flags mapped into `FPSCR`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FpFlags {
    /// Fraction rounded (mantissa incremented during rounding).
    pub fr: bool,
    /// Fraction inexact (discarded bits non-zero or disabled overflow).
    pub fi: bool,
    pub ox: bool,
    pub ux: bool,
    pub zx: bool,
    pub vx_snan: bool,
    pub vx_isi: bool,
    pub vx_idi: bool,
    pub vx_zdz: bool,
    pub vx_imz: bool,
    pub vx_sqrt: bool,
    pub vx_cvi: bool,
}

/// Result of one soft-float operation along with exact `FPSCR` flags and trap indicators.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FpResult<T> {
    pub value: T,
    pub flags: FpFlags,
    /// True if an invalid operation occurred (suppresses `frD`/`FPRF` write when `FPSCR[VE] = 1`).
    pub invalid_op: bool,
    /// True if a divide-by-zero occurred (suppresses `frD`/`FPRF` write when `FPSCR[ZE] = 1`).
    pub zero_div: bool,
}

impl<T> FpResult<T> {
    const fn exact(value: T) -> Self {
        Self {
            value,
            flags: FpFlags {
                fr: false,
                fi: false,
                ox: false,
                ux: false,
                zx: false,
                vx_snan: false,
                vx_isi: false,
                vx_idi: false,
                vx_zdz: false,
                vx_imz: false,
                vx_sqrt: false,
                vx_cvi: false,
            },
            invalid_op: false,
            zero_div: false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Class {
    Zero {
        sign: bool,
    },
    Inf {
        sign: bool,
    },
    Nan {
        bits: u64,
        is_snan: bool,
    },
    /// Normalized non-zero finite value: `(-1)^sign * (sig / 2^52) * 2^exp`, `sig ∈ [2^52, 2^53)`.
    Finite {
        sign: bool,
        exp: i32,
        sig: u64,
    },
}

#[inline]
const fn classify(bits: u64) -> Class {
    let sign = (bits & F64_SIGN_MASK) != 0;
    let raw_exp = ((bits >> 52) & 0x7FF) as i32;
    let frac = bits & F64_FRAC_MASK;
    if raw_exp == 0x7FF {
        if frac == 0 {
            Class::Inf { sign }
        } else {
            Class::Nan {
                bits,
                is_snan: (frac & QUIET_BIT) == 0,
            }
        }
    } else if raw_exp == 0 {
        if frac == 0 {
            Class::Zero { sign }
        } else {
            let lz = (frac.leading_zeros() as i32) - 11;
            Class::Finite {
                sign,
                exp: -1022 - lz,
                sig: frac << (lz as u32),
            }
        }
    } else {
        Class::Finite {
            sign,
            exp: raw_exp - 1023,
            sig: (1u64 << 52) | frac,
        }
    }
}

#[inline]
const fn is_snan(bits: u64) -> bool {
    (bits & F64_EXP_MASK) == F64_EXP_MASK && (bits & F64_FRAC_MASK) != 0 && (bits & QUIET_BIT) == 0
}

#[inline]
const fn is_nan(bits: u64) -> bool {
    (bits & F64_EXP_MASK) == F64_EXP_MASK && (bits & F64_FRAC_MASK) != 0
}

#[inline]
const fn pack_zero(sign: bool) -> u64 {
    if sign { F64_SIGN_MASK } else { 0 }
}

#[inline]
const fn pack_inf(sign: bool) -> u64 {
    if sign {
        F64_SIGN_MASK | F64_EXP_MASK
    } else {
        F64_EXP_MASK
    }
}

/// Converts a 32-bit IEEE binary32 word to 64-bit FPR format for `lfs*` (`MPCFPE32B §D.5.1`).
///
/// Preserves NaN payloads and normalizes binary32 subnormals without modifying `FPSCR`.
pub const fn f32_to_f64_load(bits: u32) -> u64 {
    let sign = ((bits >> 31) as u64) << 63;
    let exp = (bits >> 23) & 0xFF;
    let frac = bits & 0x7F_FFFF;
    if exp == 0xFF {
        sign | F64_EXP_MASK | ((frac as u64) << 29)
    } else if exp == 0 {
        if frac == 0 {
            sign
        } else {
            let lz = frac.leading_zeros() - 8;
            let norm_exp = (897 - lz) as u64;
            let norm_frac = ((frac << lz) & 0x7F_FFFF) as u64;
            sign | (norm_exp << 52) | (norm_frac << 29)
        }
    } else {
        let f64_exp = (exp + 896) as u64;
        sign | (f64_exp << 52) | ((frac as u64) << 29)
    }
}

/// Converts a 64-bit FPR value to a 32-bit IEEE binary32 word for `stfs*` (`MPCFPE32B §D.5.2`).
///
/// Performs bit packing without rounding or modifying `FPSCR`.
pub const fn f64_to_f32_store(bits: u64) -> u32 {
    let sign = ((bits >> 63) as u32) << 31;
    let exp = ((bits >> 52) & 0x7FF) as u32;
    let frac = bits & F64_FRAC_MASK;
    if exp > 896 || (exp == 0 && frac == 0) {
        let f32_exp = ((exp & 0x400) >> 3) | (exp & 0x7F);
        sign | (f32_exp << 23) | ((frac >> 29) as u32)
    } else {
        let shift = 897 - exp;
        let sig24 = (1u32 << 23) | ((frac >> 29) as u32);
        let denorm_frac = if shift < 32 { sig24 >> shift } else { 0 };
        sign | denorm_frac
    }
}

/// Adds two binary64 operands (`fadd` / `fadds`).
pub fn add(a: u64, b: u64, cfg: RoundCfg) -> FpResult<u64> {
    add_inner(a, b, false, cfg)
}

/// Subtracts `b` from `a` (`fsub` / `fsubs`), preserving NaN sign bits.
pub fn sub(a: u64, b: u64, cfg: RoundCfg) -> FpResult<u64> {
    add_inner(a, b, true, cfg)
}

fn add_inner(a: u64, b: u64, negate_b: bool, cfg: RoundCfg) -> FpResult<u64> {
    if let Some(nan_res) = propagate_nan_2(a, b) {
        return nan_res;
    }

    let ca = classify(a);
    let cb = match classify(b) {
        Class::Zero { sign } => Class::Zero {
            sign: sign ^ negate_b,
        },
        Class::Inf { sign } => Class::Inf {
            sign: sign ^ negate_b,
        },
        Class::Finite { sign, exp, sig } => Class::Finite {
            sign: sign ^ negate_b,
            exp,
            sig,
        },
        Class::Nan { .. } => unreachable!(),
    };

    match (ca, cb) {
        (Class::Inf { sign: sa }, Class::Inf { sign: sb }) => {
            if sa != sb {
                let mut res = FpResult::exact(DEFAULT_QNAN);
                res.flags.vx_isi = true;
                res.invalid_op = true;
                res
            } else {
                FpResult::exact(pack_inf(sa))
            }
        }
        (Class::Inf { sign }, _) | (_, Class::Inf { sign }) => FpResult::exact(pack_inf(sign)),
        (Class::Zero { sign: sa }, Class::Zero { sign: sb }) => {
            let sign = if sa == sb {
                sa
            } else {
                cfg.mode == RoundMode::TowardNegInf
            };
            FpResult::exact(pack_zero(sign))
        }
        (Class::Zero { .. }, Class::Finite { sign, exp, sig })
        | (Class::Finite { sign, exp, sig }, Class::Zero { .. }) => {
            round_and_pack(sign, exp, sig << 3, cfg)
        }
        (
            Class::Finite {
                sign: sa,
                exp: ea,
                sig: siga,
            },
            Class::Finite {
                sign: sb,
                exp: eb,
                sig: sigb,
            },
        ) => {
            let (hi_sign, hi_exp, hi_sig, lo_sign, lo_exp, lo_sig) =
                if (ea > eb) || (ea == eb && siga >= sigb) {
                    (sa, ea, siga, sb, eb, sigb)
                } else {
                    (sb, eb, sigb, sa, ea, siga)
                };

            // Anchor at bit 56 (4 extra bits: G, R, S + 1 borrow guard) so a 1-bit cancellation
            // during subtraction still preserves exact G, R, S.
            let a_aligned = hi_sig << 4;
            let b_aligned = shift_right_jam_u64(lo_sig << 4, (hi_exp - lo_exp) as u32);
            let sum = if hi_sign == lo_sign {
                a_aligned + b_aligned
            } else {
                a_aligned - b_aligned
            };

            if sum == 0 {
                let zero_sign = cfg.mode == RoundMode::TowardNegInf;
                return FpResult::exact(pack_zero(zero_sign));
            }

            let msb = 63 - sum.leading_zeros();
            let res_exp = hi_exp + (msb as i32 - 56);
            let sig_grs = if msb > 55 {
                shift_right_jam_u64(sum, msb - 55)
            } else {
                sum << (55 - msb)
            };
            round_and_pack(hi_sign, res_exp, sig_grs, cfg)
        }
        _ => unreachable!(),
    }
}

/// Multiplies two binary64 operands (`fmul` / `fmuls`).
pub fn mul(a: u64, b: u64, cfg: RoundCfg) -> FpResult<u64> {
    if let Some(nan_res) = propagate_nan_2(a, b) {
        return nan_res;
    }

    match (classify(a), classify(b)) {
        (Class::Inf { .. }, Class::Zero { .. }) | (Class::Zero { .. }, Class::Inf { .. }) => {
            let mut res = FpResult::exact(DEFAULT_QNAN);
            res.flags.vx_imz = true;
            res.invalid_op = true;
            res
        }
        (Class::Inf { sign: sa }, Class::Inf { sign: sb })
        | (Class::Inf { sign: sa }, Class::Finite { sign: sb, .. })
        | (Class::Finite { sign: sa, .. }, Class::Inf { sign: sb }) => {
            FpResult::exact(pack_inf(sa ^ sb))
        }
        (Class::Zero { sign: sa }, Class::Zero { sign: sb })
        | (Class::Zero { sign: sa }, Class::Finite { sign: sb, .. })
        | (Class::Finite { sign: sa, .. }, Class::Zero { sign: sb }) => {
            FpResult::exact(pack_zero(sa ^ sb))
        }
        (
            Class::Finite {
                sign: sa,
                exp: ea,
                sig: siga,
            },
            Class::Finite {
                sign: sb,
                exp: eb,
                sig: sigb,
            },
        ) => {
            let prod = u128::from(siga) * u128::from(sigb);
            let mut exp = ea + eb;
            let sig_grs = if (prod >> 105) != 0 {
                exp += 1;
                shift_right_jam_u128(prod, 50) as u64
            } else {
                shift_right_jam_u128(prod, 49) as u64
            };
            round_and_pack(sa ^ sb, exp, sig_grs, cfg)
        }
        _ => unreachable!(),
    }
}

/// Divides `a` by `b` (`fdiv` / `fdivs`).
pub fn div(a: u64, b: u64, cfg: RoundCfg) -> FpResult<u64> {
    if let Some(nan_res) = propagate_nan_2(a, b) {
        return nan_res;
    }

    match (classify(a), classify(b)) {
        (Class::Inf { .. }, Class::Inf { .. }) => {
            let mut res = FpResult::exact(DEFAULT_QNAN);
            res.flags.vx_idi = true;
            res.invalid_op = true;
            res
        }
        (Class::Zero { .. }, Class::Zero { .. }) => {
            let mut res = FpResult::exact(DEFAULT_QNAN);
            res.flags.vx_zdz = true;
            res.invalid_op = true;
            res
        }
        (Class::Finite { sign: sa, .. }, Class::Zero { sign: sb }) => {
            let mut res = FpResult::exact(pack_inf(sa ^ sb));
            res.flags.zx = true;
            res.zero_div = true;
            res
        }
        (Class::Inf { sign: sa }, Class::Zero { sign: sb })
        | (Class::Inf { sign: sa }, Class::Finite { sign: sb, .. }) => {
            FpResult::exact(pack_inf(sa ^ sb))
        }
        (Class::Zero { sign: sa }, Class::Inf { sign: sb })
        | (Class::Zero { sign: sa }, Class::Finite { sign: sb, .. })
        | (Class::Finite { sign: sa, .. }, Class::Inf { sign: sb }) => {
            FpResult::exact(pack_zero(sa ^ sb))
        }
        (
            Class::Finite {
                sign: sa,
                exp: ea,
                sig: siga,
            },
            Class::Finite {
                sign: sb,
                exp: eb,
                sig: sigb,
            },
        ) => {
            let mut exp = ea - eb;
            let num = if siga < sigb {
                exp -= 1;
                u128::from(siga) << 56
            } else {
                u128::from(siga) << 55
            };
            let den = u128::from(sigb);
            let q = num / den;
            let rem = num % den;
            let sig_grs = (q as u64) | u64::from(rem != 0);
            round_and_pack(sa ^ sb, exp, sig_grs, cfg)
        }
        _ => unreachable!(),
    }
}

/// Computes single-rounded fused multiply-add/subtract (`fmadd`, `fmsub`, `fnmadd`, `fnmsub`).
///
/// Follows `MPCFPE32B`: computes `(a * c) ± b` with exact 192-bit intermediate accumulation,
/// rounds once under `cfg`, and—when `negate_after` is set—flips the sign bit of non-NaN results
/// **after** rounding. NaN priority follows `PowerPC` operand order (`a`, then `b`, then `c`).
pub fn fma(
    a: u64,
    c: u64,
    b: u64,
    sub_b: bool,
    negate_after: bool,
    cfg: RoundCfg,
) -> FpResult<u64> {
    let any_snan = is_snan(a) || is_snan(b) || is_snan(c);
    let a_nan = is_nan(a);
    let b_nan = is_nan(b);
    let c_nan = is_nan(c);

    let ca = classify(a);
    let cc = classify(c);
    let ac_imz = matches!(
        (ca, cc),
        (Class::Inf { .. }, Class::Zero { .. }) | (Class::Zero { .. }, Class::Inf { .. })
    );

    if a_nan || b_nan || c_nan {
        let chosen = if a_nan {
            a | QUIET_BIT
        } else if b_nan {
            b | QUIET_BIT
        } else {
            c | QUIET_BIT
        };
        let mut res = FpResult::exact(chosen);
        res.flags.vx_snan = any_snan;
        res.flags.vx_imz = ac_imz;
        res.invalid_op = any_snan || ac_imz;
        return res;
    }

    if ac_imz {
        let mut res = FpResult::exact(DEFAULT_QNAN);
        res.flags.vx_imz = true;
        res.invalid_op = true;
        return res;
    }

    let cb = match classify(b) {
        Class::Zero { sign } => Class::Zero { sign: sign ^ sub_b },
        Class::Inf { sign } => Class::Inf { sign: sign ^ sub_b },
        Class::Finite { sign, exp, sig } => Class::Finite {
            sign: sign ^ sub_b,
            exp,
            sig,
        },
        Class::Nan { .. } => unreachable!(),
    };

    let mut res = match (ca, cc, cb) {
        // Product is infinity
        (Class::Inf { sign: sa }, Class::Inf { sign: sc }, Class::Inf { sign: sb })
        | (Class::Inf { sign: sa }, Class::Finite { sign: sc, .. }, Class::Inf { sign: sb })
        | (Class::Finite { sign: sa, .. }, Class::Inf { sign: sc }, Class::Inf { sign: sb }) => {
            let sp = sa ^ sc;
            if sp != sb {
                let mut r = FpResult::exact(DEFAULT_QNAN);
                r.flags.vx_isi = true;
                r.invalid_op = true;
                return r;
            }
            FpResult::exact(pack_inf(sp))
        }
        (Class::Inf { sign: sa }, Class::Inf { sign: sc }, _)
        | (Class::Inf { sign: sa }, Class::Finite { sign: sc, .. }, _)
        | (Class::Finite { sign: sa, .. }, Class::Inf { sign: sc }, _) => {
            FpResult::exact(pack_inf(sa ^ sc))
        }
        // Product is finite/zero and b is infinity
        (_, _, Class::Inf { sign: sb }) => FpResult::exact(pack_inf(sb)),
        // Product is zero
        (Class::Zero { sign: sa }, Class::Zero { sign: sc }, Class::Zero { sign: sb })
        | (Class::Zero { sign: sa }, Class::Finite { sign: sc, .. }, Class::Zero { sign: sb })
        | (Class::Finite { sign: sa, .. }, Class::Zero { sign: sc }, Class::Zero { sign: sb }) => {
            let sp = sa ^ sc;
            let sign = if sp == sb {
                sp
            } else {
                cfg.mode == RoundMode::TowardNegInf
            };
            FpResult::exact(pack_zero(sign))
        }
        (
            Class::Zero { .. },
            _,
            Class::Finite {
                sign: sb,
                exp: eb,
                sig: sigb,
            },
        )
        | (
            _,
            Class::Zero { .. },
            Class::Finite {
                sign: sb,
                exp: eb,
                sig: sigb,
            },
        ) => round_and_pack(sb, eb, sigb << 3, cfg),
        // Product is finite non-zero and b is zero -> exact mul
        (
            Class::Finite {
                sign: sa,
                exp: ea,
                sig: siga,
            },
            Class::Finite {
                sign: sc,
                exp: ec,
                sig: sigc,
            },
            Class::Zero { .. },
        ) => {
            let prod = u128::from(siga) * u128::from(sigc);
            let mut exp = ea + ec;
            let sig_grs = if (prod >> 105) != 0 {
                exp += 1;
                shift_right_jam_u128(prod, 50) as u64
            } else {
                shift_right_jam_u128(prod, 49) as u64
            };
            round_and_pack(sa ^ sc, exp, sig_grs, cfg)
        }
        // All three operands are finite non-zero: exact 192-bit accumulation.
        (
            Class::Finite {
                sign: sa,
                exp: ea,
                sig: siga,
            },
            Class::Finite {
                sign: sc,
                exp: ec,
                sig: sigc,
            },
            Class::Finite {
                sign: sb,
                exp: eb,
                sig: sigb,
            },
        ) => {
            let p_sign = sa ^ sc;
            let prod = u128::from(siga) * u128::from(sigc);
            let (p_exp, p_sig) = if (prod >> 105) != 0 {
                (ea + ec + 1, prod)
            } else {
                (ea + ec, prod << 1)
            };
            let b_sig = u128::from(sigb) << 53;

            // Anchor both 106-bit significands at bit 165 inside U192 (shift 60).
            let p_192 = U192::from_u128_shifted(p_sig, 60);
            let b_192 = U192::from_u128_shifted(b_sig, 60);

            let (base_exp, hi_op, lo_op, hi_sign, lo_sign) = if p_exp >= eb {
                (
                    p_exp,
                    p_192,
                    b_192.shift_right_jam((p_exp - eb) as u32),
                    p_sign,
                    sb,
                )
            } else {
                (
                    eb,
                    b_192,
                    p_192.shift_right_jam((eb - p_exp) as u32),
                    sb,
                    p_sign,
                )
            };

            let (res_sign, acc) = if hi_sign == lo_sign {
                (hi_sign, hi_op.add(lo_op))
            } else if hi_op >= lo_op {
                (hi_sign, hi_op.sub(lo_op))
            } else {
                (lo_sign, lo_op.sub(hi_op))
            };

            match acc.msb_index() {
                None => FpResult::exact(pack_zero(cfg.mode == RoundMode::TowardNegInf)),
                Some(msb) => {
                    let res_exp = base_exp + (msb as i32 - 165);
                    let sig_grs = if msb > 55 {
                        acc.shift_right_jam(msb - 55).lo as u64
                    } else {
                        (acc.lo as u64) << (55 - msb)
                    };
                    round_and_pack(res_sign, res_exp, sig_grs, cfg)
                }
            }
        }
        _ => unreachable!(),
    };

    if negate_after && !is_nan(res.value) {
        res.value ^= F64_SIGN_MASK;
    }
    res
}

/// Computes IEEE 754 square root (`fsqrt` / `fsqrts`, and backing `frsqrte`).
pub fn sqrt(a: u64, cfg: RoundCfg) -> FpResult<u64> {
    match classify(a) {
        Class::Nan { bits, is_snan } => {
            let mut res = FpResult::exact(bits | QUIET_BIT);
            res.flags.vx_snan = is_snan;
            res.invalid_op = is_snan;
            res
        }
        Class::Zero { sign } => FpResult::exact(pack_zero(sign)),
        Class::Inf { sign: false } => FpResult::exact(pack_inf(false)),
        Class::Inf { sign: true } | Class::Finite { sign: true, .. } => {
            let mut res = FpResult::exact(DEFAULT_QNAN);
            res.flags.vx_sqrt = true;
            res.invalid_op = true;
            res
        }
        Class::Finite {
            sign: false,
            mut exp,
            sig,
        } => {
            let rad = if (exp & 1) != 0 {
                exp -= 1;
                u128::from(sig) << 59
            } else {
                u128::from(sig) << 58
            };
            let q = rad.isqrt();
            let rem = rad - q * q;
            let sig_grs = (q as u64) | u64::from(rem != 0);
            round_and_pack(false, exp / 2, sig_grs, cfg)
        }
    }
}

/// Rounds a binary64 operand to binary32 precision and range (`frsp`), returning binary64 bits.
pub fn frsp(a: u64, mut cfg: RoundCfg) -> FpResult<u64> {
    cfg.precision = Precision::Single;
    match classify(a) {
        Class::Nan { bits, is_snan } => {
            let mut res = FpResult::exact((bits | QUIET_BIT) & !0x1FFF_FFFF);
            res.flags.vx_snan = is_snan;
            res.invalid_op = is_snan;
            res
        }
        Class::Zero { sign } => FpResult::exact(pack_zero(sign)),
        Class::Inf { sign } => FpResult::exact(pack_inf(sign)),
        Class::Finite { sign, exp, sig } => round_and_pack(sign, exp, sig << 3, cfg),
    }
}

/// Converts a binary64 operand to a 32-bit signed integer (`fctiw` / `fctiwz`; `MPCFPE32B §D.4.2`).
pub fn to_i32(a: u64, mode: RoundMode) -> FpResult<u32> {
    match classify(a) {
        Class::Nan { is_snan, .. } => {
            let mut res = FpResult::exact(0x8000_0000);
            res.flags.vx_snan = is_snan;
            res.flags.vx_cvi = true;
            res.invalid_op = true;
            res
        }
        Class::Inf { sign } => {
            let mut res = FpResult::exact(if sign { 0x8000_0000 } else { 0x7FFF_FFFF });
            res.flags.vx_cvi = true;
            res.invalid_op = true;
            res
        }
        Class::Zero { .. } => FpResult::exact(0),
        Class::Finite { sign, exp, sig } => {
            if exp > 31 {
                let mut res = FpResult::exact(if sign { 0x8000_0000 } else { 0x7FFF_FFFF });
                res.flags.vx_cvi = true;
                res.invalid_op = true;
                return res;
            }
            let shifted = shift_right_jam_u64(sig << 3, (52 - exp) as u32);
            let int_part = shifted >> 3;
            let round_bits = (shifted & 0x7) as u8;
            let inc = should_round_up(sign, (int_part & 1) != 0, round_bits, mode);
            let mag = int_part + u64::from(inc);

            if (!sign && mag > 0x7FFF_FFFF) || (sign && mag > 0x8000_0000) {
                let mut res = FpResult::exact(if sign { 0x8000_0000 } else { 0x7FFF_FFFF });
                res.flags.vx_cvi = true;
                res.invalid_op = true;
                return res;
            }

            let val = if sign {
                (0u32).wrapping_sub(mag as u32)
            } else {
                mag as u32
            };
            let mut res = FpResult::exact(val);
            res.flags.fr = inc;
            res.flags.fi = round_bits != 0;
            res
        }
    }
}

/// Propagates NaNs for binary operations (`frA` takes precedence over `frB`; `MPCFPE32B §3.3.6.1.1`).
fn propagate_nan_2(a: u64, b: u64) -> Option<FpResult<u64>> {
    let a_nan = is_nan(a);
    let b_nan = is_nan(b);
    if !a_nan && !b_nan {
        return None;
    }
    let any_snan = is_snan(a) || is_snan(b);
    let chosen = if a_nan { a | QUIET_BIT } else { b | QUIET_BIT };
    let mut res = FpResult::exact(chosen);
    res.flags.vx_snan = any_snan;
    res.invalid_op = any_snan;
    Some(res)
}

/// Unified IEEE 754 / `PowerPC` rounding and packing core (`MPCFPE32B §3.3.5`, `§3.3.6.2`).
///
/// Expects `sig_grs` normalized with MSB at bit 55 (`sig_grs ∈ [2^55, 2^56)`), where bits
/// `55..=3` hold the 53-bit significand and bits `2..=0` hold `(G, R, S)`.
fn round_and_pack(sign: bool, mut exp: i32, sig_grs: u64, cfg: RoundCfg) -> FpResult<u64> {
    let (sig_bits, min_exp, max_exp, trap_adj, sig_in) = match cfg.precision {
        Precision::Double => (53u32, -1022i32, 1023i32, 1536i32, sig_grs),
        Precision::Single => (
            24u32,
            -126i32,
            127i32,
            192i32,
            shift_right_jam_u64(sig_grs, 29),
        ),
    };

    let mut flags = FpFlags::default();

    // 1. Underflow (tininess tested BEFORE rounding per MPCFPE32B §3.3.5).
    if exp < min_exp {
        if cfg.ue {
            flags.ux = true;
            exp += trap_adj;
            let round_bits = (sig_in & 0x7) as u8;
            let mut mag = sig_in >> 3;
            let inc = should_round_up(sign, (mag & 1) != 0, round_bits, cfg.mode);
            if inc {
                mag += 1;
                if mag == (1u64 << sig_bits) {
                    mag >>= 1;
                    exp += 1;
                }
            }
            flags.fr = inc;
            flags.fi = round_bits != 0;
            let value = pack_normal_in_f64(sign, exp, mag, cfg.precision);
            return FpResult {
                value,
                flags,
                invalid_op: false,
                zero_div: false,
            };
        }

        let shift = (min_exp - exp) as u32;
        let shifted = shift_right_jam_u64(sig_in, shift);
        let round_bits = (shifted & 0x7) as u8;
        let mut mag = shifted >> 3;
        let mut inexact = round_bits != 0;
        let inc = should_round_up(sign, (mag & 1) != 0, round_bits, cfg.mode);
        if inc {
            mag += 1;
        }

        let min_norm_mag = 1u64 << (sig_bits - 1);
        if cfg.non_ieee && mag < min_norm_mag {
            mag = 0;
            inexact = true;
        }

        flags.fr = inc && !(cfg.non_ieee && mag == 0);
        flags.fi = inexact;
        flags.ux = inexact;

        let value = if mag == 0 {
            pack_zero(sign)
        } else if mag >= min_norm_mag {
            pack_normal_in_f64(sign, min_exp, mag, cfg.precision)
        } else {
            pack_subnormal_in_f64(sign, min_exp, mag, cfg.precision)
        };
        return FpResult {
            value,
            flags,
            invalid_op: false,
            zero_div: false,
        };
    }

    // 2. Normal rounding.
    let round_bits = (sig_in & 0x7) as u8;
    let mut mag = sig_in >> 3;
    let inexact = round_bits != 0;
    let inc = should_round_up(sign, (mag & 1) != 0, round_bits, cfg.mode);
    if inc {
        mag += 1;
        if mag == (1u64 << sig_bits) {
            mag >>= 1;
            exp += 1;
        }
    }

    // 3. Overflow (tested AFTER rounding per MPCFPE32B §3.3.6.2.1).
    if exp > max_exp {
        flags.ox = true;
        if cfg.oe {
            exp -= trap_adj;
            flags.fr = inc;
            flags.fi = inexact;
            let value = pack_normal_in_f64(sign, exp, mag, cfg.precision);
            return FpResult {
                value,
                flags,
                invalid_op: false,
                zero_div: false,
            };
        }

        flags.fi = true;
        let to_inf = match cfg.mode {
            RoundMode::NearestEven => true,
            RoundMode::TowardZero => false,
            RoundMode::TowardPosInf => !sign,
            RoundMode::TowardNegInf => sign,
        };
        flags.fr = to_inf;
        let value = if to_inf {
            pack_inf(sign)
        } else {
            let max_bits = match cfg.precision {
                Precision::Double => F64_MAX_FINITE,
                Precision::Single => F32_MAX_AS_F64,
            };
            if sign {
                F64_SIGN_MASK | max_bits
            } else {
                max_bits
            }
        };
        return FpResult {
            value,
            flags,
            invalid_op: false,
            zero_div: false,
        };
    }

    flags.fr = inc;
    flags.fi = inexact;
    let value = pack_normal_in_f64(sign, exp, mag, cfg.precision);
    FpResult {
        value,
        flags,
        invalid_op: false,
        zero_div: false,
    }
}

#[inline]
const fn should_round_up(sign: bool, lsb: bool, round_bits: u8, mode: RoundMode) -> bool {
    if round_bits == 0 {
        return false;
    }
    match mode {
        RoundMode::NearestEven => round_bits > 0b100 || (round_bits == 0b100 && lsb),
        RoundMode::TowardZero => false,
        RoundMode::TowardPosInf => !sign,
        RoundMode::TowardNegInf => sign,
    }
}

#[inline]
const fn pack_normal_in_f64(sign: bool, exp: i32, mag: u64, prec: Precision) -> u64 {
    let sign_bit = if sign { F64_SIGN_MASK } else { 0 };
    let biased = ((exp + 1023) as u64) & 0x7FF;
    let frac = match prec {
        Precision::Double => mag & F64_FRAC_MASK,
        Precision::Single => (mag & 0x7F_FFFF) << 29,
    };
    sign_bit | (biased << 52) | frac
}

#[inline]
const fn pack_subnormal_in_f64(sign: bool, min_exp: i32, mag: u64, prec: Precision) -> u64 {
    let sign_bit = if sign { F64_SIGN_MASK } else { 0 };
    match prec {
        Precision::Double => sign_bit | (mag & F64_FRAC_MASK),
        // Binary32 subnormals are exact normal numbers in binary64 FPR format.
        Precision::Single => {
            let lz = (mag.leading_zeros() as i32) - 40;
            let norm_exp = min_exp - lz;
            let norm_mag = mag << (lz as u32);
            let biased = ((norm_exp + 1023) as u64) & 0x7FF;
            sign_bit | (biased << 52) | ((norm_mag & 0x7F_FFFF) << 29)
        }
    }
}

#[inline]
const fn shift_right_jam_u64(val: u64, dist: u32) -> u64 {
    if dist == 0 {
        val
    } else if dist < 64 {
        (val >> dist) | (((val & ((1u64 << dist) - 1)) != 0) as u64)
    } else {
        (val != 0) as u64
    }
}

#[inline]
const fn shift_right_jam_u128(val: u128, dist: u32) -> u128 {
    if dist == 0 {
        val
    } else if dist < 128 {
        (val >> dist) | (((val & ((1u128 << dist) - 1)) != 0) as u128)
    } else {
        (val != 0) as u128
    }
}

/// 192-bit unsigned integer for exact single-rounded FMA accumulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct U192 {
    hi: u64,
    lo: u128,
}

impl U192 {
    #[inline]
    const fn from_u128_shifted(v: u128, shift: u32) -> Self {
        if shift == 0 {
            Self { hi: 0, lo: v }
        } else {
            Self {
                hi: (v >> (128 - shift)) as u64,
                lo: v << shift,
            }
        }
    }

    #[inline]
    const fn add(self, rhs: Self) -> Self {
        let (lo, carry) = self.lo.overflowing_add(rhs.lo);
        let hi = self.hi.wrapping_add(rhs.hi).wrapping_add(carry as u64);
        Self { hi, lo }
    }

    #[inline]
    const fn sub(self, rhs: Self) -> Self {
        let (lo, borrow) = self.lo.overflowing_sub(rhs.lo);
        let hi = self.hi.wrapping_sub(rhs.hi).wrapping_sub(borrow as u64);
        Self { hi, lo }
    }

    #[inline]
    const fn msb_index(self) -> Option<u32> {
        if self.hi != 0 {
            Some(191 - self.hi.leading_zeros())
        } else if self.lo != 0 {
            Some(127 - self.lo.leading_zeros())
        } else {
            None
        }
    }

    #[inline]
    const fn shift_right_jam(self, dist: u32) -> Self {
        if dist == 0 {
            self
        } else if dist < 128 {
            let hi = if dist < 64 { self.hi >> dist } else { 0 };
            let lost = (self.lo & ((1u128 << dist) - 1)) != 0;
            let lo = (self.lo >> dist) | ((self.hi as u128) << (128 - dist)) | (lost as u128);
            Self { hi, lo }
        } else if dist < 192 {
            let d = dist - 128;
            let lost = self.lo != 0 || (d > 0 && (self.hi & ((1u64 << d) - 1)) != 0);
            Self {
                hi: 0,
                lo: ((self.hi >> d) as u128) | (lost as u128),
            }
        } else {
            Self {
                hi: 0,
                lo: (self.hi != 0 || self.lo != 0) as u128,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg_f64(mode: RoundMode) -> RoundCfg {
        RoundCfg {
            mode,
            precision: Precision::Double,
            oe: false,
            ue: false,
            non_ieee: false,
        }
    }

    fn cfg_f32(mode: RoundMode) -> RoundCfg {
        RoundCfg {
            mode,
            precision: Precision::Single,
            oe: false,
            ue: false,
            non_ieee: false,
        }
    }

    /// Deterministic `SplitMix64` generator for reproducible differential test vectors.
    struct Rng(u64);

    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        }

        fn next_interesting_f64(&mut self) -> u64 {
            let r = self.next();
            let sign = (r & 1) << 63;
            let exp_sel = (r >> 1) & 0xF;
            let exp: u64 = match exp_sel {
                0 => 0,                         // subnormal / zero
                1 => 1,                         // min normal
                2 => 0x3FF,                     // 1.0
                3 => 0x3FE,                     // 0.5
                4 => 0x400,                     // 2.0
                5 => 0x433,                     // 2^52
                6 => 0x7FE,                     // max normal
                7 => 0x3FF + ((r >> 8) & 0x3F), // near 1.0 (+exp)
                8 => 0x3FF - ((r >> 8) & 0x3F), // near 1.0 (-exp)
                9 => 0x381 + ((r >> 8) & 0x7F), // f32 range
                _ => ((r >> 8) % 0x7FE) + 1,    // full normal range
            };
            let frac_sel = (r >> 5) & 0x7;
            let frac = match frac_sel {
                0 => 0,
                1 => 1,
                2 => F64_FRAC_MASK,
                3 => 1u64 << 51,
                4 => (1u64 << 51) | 1,
                _ => self.next() & F64_FRAC_MASK,
            };
            sign | (exp << 52) | frac
        }

        fn next_interesting_f32(&mut self) -> f32 {
            let r = self.next();
            let sign = ((r & 1) as u32) << 31;
            let exp_sel = (r >> 1) & 0x7;
            let exp: u32 = match exp_sel {
                0 => 0,   // subnormal / zero
                1 => 1,   // min normal
                2 => 127, // 1.0
                3 => 254, // max normal
                4 => 127 + (((r >> 8) & 0x1F) as u32),
                5 => 127 - (((r >> 8) & 0x1F) as u32),
                _ => (((r >> 8) % 254) as u32) + 1,
            };
            let frac = (self.next() as u32) & 0x7F_FFFF;
            f32::from_bits(sign | (exp << 23) | frac)
        }
    }

    fn ordered_f64_key(bits: u64) -> i64 {
        let s = bits as i64;
        if s < 0 {
            !(s & 0x7FFF_FFFF_FFFF_FFFF)
        } else {
            s
        }
    }

    #[test]
    fn rn_mode_matches_native_ieee754_f64_across_adversarial_and_random_vectors() {
        let edges: &[u64] = &[
            0x0000_0000_0000_0000, // +0.0
            0x8000_0000_0000_0000, // -0.0
            0x0000_0000_0000_0001, // +min subnormal
            0x8000_0000_0000_0001, // -min subnormal
            0x000F_FFFF_FFFF_FFFF, // +max subnormal
            0x0010_0000_0000_0000, // +min normal
            0x3FE0_0000_0000_0000, // 0.5
            0x3FF0_0000_0000_0000, // 1.0
            0x3FF0_0000_0000_0001, // 1.0 + eps
            0x3FEF_FFFF_FFFF_FFFF, // 1.0 - eps/2
            0xBFF0_0000_0000_0000, // -1.0
            0x4000_0000_0000_0000, // 2.0
            0x4008_0000_0000_0000, // 3.0
            0x7FEF_FFFF_FFFF_FFFF, // +MAX
            0xFFEF_FFFF_FFFF_FFFF, // -MAX
            0x7FF0_0000_0000_0000, // +Inf
            0xFFF0_0000_0000_0000, // -Inf
        ];

        let cfg = cfg_f64(RoundMode::NearestEven);

        // Exhaustive pair matrix on edge values.
        for &a in edges {
            let fa = f64::from_bits(a);
            let sq_ref = fa.sqrt();
            let sq_got = sqrt(a, cfg);
            if sq_ref.is_nan() {
                assert!(is_nan(sq_got.value), "sqrt({a:#x}) expected NaN");
            } else {
                assert_eq!(sq_got.value, sq_ref.to_bits(), "sqrt({a:#x})");
            }

            let sp_ref = f64::from(fa as f32);
            let sp_got = frsp(a, cfg);
            if sp_ref.is_nan() {
                assert!(is_nan(sp_got.value));
            } else {
                assert_eq!(sp_got.value, sp_ref.to_bits(), "frsp({a:#x})");
            }

            for &b in edges {
                let fb = f64::from_bits(b);
                for (name, got, ref_val) in [
                    ("add", add(a, b, cfg).value, fa + fb),
                    ("sub", sub(a, b, cfg).value, fa - fb),
                    ("mul", mul(a, b, cfg).value, fa * fb),
                    ("div", div(a, b, cfg).value, fa / fb),
                ] {
                    if ref_val.is_nan() {
                        assert!(is_nan(got), "{name}({a:#x}, {b:#x}) expected NaN");
                    } else {
                        assert_eq!(got, ref_val.to_bits(), "{name}({a:#x}, {b:#x})");
                    }
                }
            }
        }

        // 4,000 pseudorandom differential vectors for add/sub/mul/div/fma/sqrt/frsp.
        let mut rng = Rng(0x1234_5678_9ABC_DEF0);
        for _ in 0..4000 {
            let a = rng.next_interesting_f64();
            let b = rng.next_interesting_f64();
            let c = rng.next_interesting_f64();
            let (fa, fb, fc) = (f64::from_bits(a), f64::from_bits(b), f64::from_bits(c));

            assert_eq!(add(a, b, cfg).value, (fa + fb).to_bits());
            assert_eq!(sub(a, b, cfg).value, (fa - fb).to_bits());
            assert_eq!(mul(a, b, cfg).value, (fa * fb).to_bits());
            let d_ref = fa / fb;
            if !d_ref.is_nan() {
                assert_eq!(div(a, b, cfg).value, d_ref.to_bits());
            }
            let fma_ref = fa.mul_add(fc, fb);
            if !fma_ref.is_nan() {
                assert_eq!(
                    fma(a, c, b, false, false, cfg).value,
                    fma_ref.to_bits(),
                    "fma({a:#x}, {c:#x}, {b:#x})"
                );
            }
            let sq_ref = fa.sqrt();
            if !sq_ref.is_nan() {
                assert_eq!(sqrt(a, cfg).value, sq_ref.to_bits());
            }
            assert_eq!(frsp(a, cfg).value, f64::from(fa as f32).to_bits());
        }
    }

    #[test]
    fn f32_multiply_exact_f64_oracle_verifies_all_four_rounding_modes_and_flags() {
        // Product of any two f32 values has <= 48 significand bits, so f64(a)*f64(b) is exact!
        let mut rng = Rng(0xCAFE_BABE_DEAD_BEEF);
        let modes = [
            RoundMode::NearestEven,
            RoundMode::TowardZero,
            RoundMode::TowardPosInf,
            RoundMode::TowardNegInf,
        ];

        for _ in 0..2000 {
            let fa = rng.next_interesting_f32();
            let fb = rng.next_interesting_f32();
            let exact = f64::from(fa) * f64::from(fb);
            let a_bits = f64::from(fa).to_bits();
            let b_bits = f64::from(fb).to_bits();

            for mode in modes {
                let res = mul(a_bits, b_bits, cfg_f32(mode));
                let got_f64 = f64::from_bits(res.value);
                // Verify single-precision representability (low 29 frac bits zero when finite).
                if got_f64.is_finite() {
                    assert_eq!(res.value & 0x1FFF_FFFF, 0);
                }

                // Exact mathematical bound checks per rounding mode.
                if exact == 0.0 {
                    assert_eq!(got_f64, 0.0);
                    assert_eq!(res.value >> 63, exact.to_bits() >> 63);
                    assert!(!res.flags.fi);
                } else {
                    match mode {
                        RoundMode::TowardZero => {
                            assert!(got_f64.abs() <= exact.abs());
                            assert_eq!(got_f64 == exact, !res.flags.fi);
                        }
                        RoundMode::TowardPosInf => {
                            assert!(got_f64 >= exact);
                            assert_eq!(got_f64 == exact, !res.flags.fi);
                        }
                        RoundMode::TowardNegInf => {
                            assert!(got_f64 <= exact);
                            assert_eq!(got_f64 == exact, !res.flags.fi);
                        }
                        RoundMode::NearestEven => {
                            let rn_ref = f64::from(exact as f32);
                            assert_eq!(res.value, rn_ref.to_bits());
                            assert_eq!(got_f64 == exact, !res.flags.fi);
                        }
                    }
                    // Verify overflow flag iff |exact| >= 2^128 (or rounded to >= 2^128).
                    if exact.abs() >= f64::from(f32::MAX) * 2.0 {
                        assert!(res.flags.ox);
                    }
                }
            }
        }
    }

    #[test]
    fn four_rounding_modes_monotonicity_one_ulp_and_symmetry_invariants() {
        let mut rng = Rng(0x0102_0304_0506_0708);

        for _ in 0..1500 {
            let a = rng.next_interesting_f64();
            let b = rng.next_interesting_f64();
            let c = rng.next_interesting_f64();

            for op_idx in 0..4 {
                let eval = |mode: RoundMode, x: u64, y: u64, z: u64| match op_idx {
                    0 => add(x, y, cfg_f64(mode)),
                    1 => mul(x, y, cfg_f64(mode)),
                    2 => div(x, y, cfg_f64(mode)),
                    _ => fma(x, z, y, false, false, cfg_f64(mode)),
                };

                let rn = eval(RoundMode::NearestEven, a, b, c);
                let rz = eval(RoundMode::TowardZero, a, b, c);
                let rp = eval(RoundMode::TowardPosInf, a, b, c);
                let rm = eval(RoundMode::TowardNegInf, a, b, c);

                if is_nan(rn.value) {
                    continue;
                }

                // Ordering: RM <= RN <= RP, and RM <= RZ <= RP.
                let k_rm = ordered_f64_key(rm.value);
                let k_rn = ordered_f64_key(rn.value);
                let k_rz = ordered_f64_key(rz.value);
                let k_rp = ordered_f64_key(rp.value);
                assert!(
                    k_rm <= k_rn && k_rn <= k_rp,
                    "op={op_idx} a={a:#x} b={b:#x}"
                );
                assert!(
                    k_rm <= k_rz && k_rz <= k_rp,
                    "op={op_idx} a={a:#x} b={b:#x}"
                );

                // Exactness invariant: RP and RM differ by 0 ULP iff exact, else 1 ULP
                // (ignoring the +0/-0 sign flip on exact cancellation).
                let both_zero =
                    (rp.value & !F64_SIGN_MASK) == 0 && (rm.value & !F64_SIGN_MASK) == 0;
                if !both_zero {
                    if !rn.flags.fi {
                        assert_eq!(rp.value, rm.value, "exact result must match across modes");
                    } else {
                        assert_eq!(
                            k_rp - k_rm,
                            1,
                            "inexact RP and RM must differ by exactly 1 ULP (op={op_idx})"
                        );
                    }
                }

                // Symmetry law on unary-negated problem: RM(-f) == -RP(f) for mul/div/add.
                if op_idx == 0 {
                    let neg_rm = add(
                        a ^ F64_SIGN_MASK,
                        b ^ F64_SIGN_MASK,
                        cfg_f64(RoundMode::TowardNegInf),
                    );
                    if !both_zero {
                        assert_eq!(neg_rm.value, rp.value ^ F64_SIGN_MASK);
                        assert_eq!(neg_rm.flags.fr, rp.flags.fr);
                        assert_eq!(neg_rm.flags.fi, rp.flags.fi);
                    }
                }
            }
        }
    }

    #[test]
    fn powerpc_corner_cases_zero_signs_overflow_table_tininess_fnmadd_and_fctiw() {
        // 1. (+0.0) + (-0.0) and (+x) + (-x) produce -0.0 ONLY in TowardNegInf.
        let pos0 = 0.0f64.to_bits();
        let neg0 = (-0.0f64).to_bits();
        let one = 1.0f64.to_bits();
        let neg_one = (-1.0f64).to_bits();
        for mode in [
            RoundMode::NearestEven,
            RoundMode::TowardZero,
            RoundMode::TowardPosInf,
        ] {
            assert_eq!(add(pos0, neg0, cfg_f64(mode)).value, pos0);
            assert_eq!(add(one, neg_one, cfg_f64(mode)).value, pos0);
        }
        assert_eq!(
            add(pos0, neg0, cfg_f64(RoundMode::TowardNegInf)).value,
            neg0
        );
        assert_eq!(
            add(one, neg_one, cfg_f64(RoundMode::TowardNegInf)).value,
            neg0
        );

        // 2. MPCFPE32B Table 3-15 disabled overflow defaults across all 4 rounding modes.
        let max_pos = F64_MAX_FINITE;
        let max_neg = F64_SIGN_MASK | F64_MAX_FINITE;
        let two = 2.0f64.to_bits();
        assert_eq!(
            mul(max_pos, two, cfg_f64(RoundMode::NearestEven)).value,
            pack_inf(false)
        );
        assert_eq!(
            mul(max_pos, two, cfg_f64(RoundMode::TowardZero)).value,
            max_pos
        );
        assert_eq!(
            mul(max_pos, two, cfg_f64(RoundMode::TowardPosInf)).value,
            pack_inf(false)
        );
        assert_eq!(
            mul(max_pos, two, cfg_f64(RoundMode::TowardNegInf)).value,
            max_pos
        );

        assert_eq!(
            mul(max_neg, two, cfg_f64(RoundMode::NearestEven)).value,
            pack_inf(true)
        );
        assert_eq!(
            mul(max_neg, two, cfg_f64(RoundMode::TowardZero)).value,
            max_neg
        );
        assert_eq!(
            mul(max_neg, two, cfg_f64(RoundMode::TowardPosInf)).value,
            max_neg
        );
        assert_eq!(
            mul(max_neg, two, cfg_f64(RoundMode::TowardNegInf)).value,
            pack_inf(true)
        );

        // 3. Enabled overflow (OE=1) subtracts 1536 from exponent instead of clamping to Inf.
        let mut oe_cfg = cfg_f64(RoundMode::NearestEven);
        oe_cfg.oe = true;
        let oe_res = mul(max_pos, two, oe_cfg);
        assert!(oe_res.flags.ox);
        assert!(!oe_res.flags.fi);
        // exp = 1024 - 1536 = -512 -> biased = 511 (0x1FF), frac = all 1s.
        assert_eq!(oe_res.value, (0x1FFu64 << 52) | F64_FRAC_MASK);

        // 4. Tininess BEFORE rounding: value just below 2^-1022 that rounds up to 2^-1022
        // MUST still set UX = true (MPCFPE32B §3.3.5).
        let max_subnorm = 0x000F_FFFF_FFFF_FFFFu64; // (1 - 2^-52) * 2^-1022
        let tiny_add = 0x0000_0000_0000_0001u64; // 2^-1074
        // (max_subnorm + 0.75 * 2^-1074) via mul: max_subnorm * (1 + 2^-53) -> tiny before rounding,
        // rounds UP to min_normal (0x0010_0000_0000_0000), UX must be 1!
        let just_over_one = 0x3FF0_0000_0000_0001u64; // 1 + 2^-52
        // Actually (1 - 2^-52) * (1 + 2^-53) is below 1.0: use fma(max_subnorm, 1.0, tiny_add*0.75).
        let three_quarters = 0.75f64.to_bits();
        let tiny_res = fma(
            tiny_add,
            three_quarters,
            max_subnorm,
            false,
            false,
            cfg_f64(RoundMode::NearestEven),
        );
        assert_eq!(tiny_res.value, 0x0010_0000_0000_0000); // rounded up to min_normal
        assert!(tiny_res.flags.ux, "tininess before rounding must set UX");
        assert!(tiny_res.flags.fi);
        assert!(tiny_res.flags.fr);
        let _ = just_over_one;

        // 5. fnmadd rounds (a*c + b) FIRST under FPSCR[RN], THEN negates (MPCFPE32B p.393).
        // Compute fnmadd(1.0, 2^-54, 1.0) in TowardPosInf:
        //   inner (1.0 + 2^-54) rounds UP to (1.0 + 2^-52), THEN negates -> -(1.0 + 2^-52)!
        //   (Had it negated before rounding, TowardPosInf would have rounded -(1+2^-54) to -1.0.)
        let tiny_eps = f64::from_bits((1023 - 54) << 52).to_bits();
        let fnm = fma(
            one,
            tiny_eps,
            one,
            false,
            true,
            cfg_f64(RoundMode::TowardPosInf),
        );
        assert_eq!(fnm.value, (0x3FF0_0000_0000_0001u64) | F64_SIGN_MASK);

        // 6. Single-rounded FMA catastrophic cancellation (100+ bits cancel cleanly).
        let big = (1.0f64 + f64::from_bits((1023 - 26) << 52)).to_bits(); // 1 + 2^-26
        // big * big = 1 + 2^-25 + 2^-52 (exact 53 bits, wait: try 1 + 2^-27 -> 2^-54 tail!)
        let x = f64::from_bits(0x3FF0_0000_0000_0001).to_bits(); // 1 + 2^-52
        let neg_two_eps = (-1.0 - 2.0 * f64::from_bits((1023 - 52) << 52)).to_bits();
        // x * x - (1 + 2*2^-52) = 2^-104 exactly! (Double-rounded mul+sub would yield 0.0.)
        let cancel = fma(
            x,
            x,
            neg_two_eps,
            false,
            false,
            cfg_f64(RoundMode::NearestEven),
        );
        assert_eq!(cancel.value, ((1023u64 - 104) << 52));
        assert!(!cancel.flags.fi);
        let _ = big;

        // 7. fctiw / fctiwz rounding, ties-to-even, saturation, and NaN -> 0x8000_0000.
        assert_eq!(to_i32(0.5f64.to_bits(), RoundMode::NearestEven).value, 0);
        assert_eq!(to_i32(1.5f64.to_bits(), RoundMode::NearestEven).value, 2);
        assert_eq!(
            to_i32((-1.5f64).to_bits(), RoundMode::NearestEven).value,
            (-2i32) as u32
        );
        assert_eq!(
            to_i32((-1.5f64).to_bits(), RoundMode::TowardZero).value,
            (-1i32) as u32
        );
        assert_eq!(to_i32(1.1f64.to_bits(), RoundMode::TowardPosInf).value, 2);
        assert_eq!(
            to_i32((-1.1f64).to_bits(), RoundMode::TowardNegInf).value,
            (-2i32) as u32
        );

        let sat_hi = to_i32(2_147_483_647.5f64.to_bits(), RoundMode::NearestEven);
        assert_eq!(sat_hi.value, 0x7FFF_FFFF);
        assert!(sat_hi.flags.vx_cvi && sat_hi.invalid_op);

        // -2^31 - 0.5 ties-to-even -> exact i32::MIN (valid!), but TowardNegInf overflows!
        let tie_lo = to_i32((-2_147_483_648.5f64).to_bits(), RoundMode::NearestEven);
        assert_eq!(tie_lo.value, 0x8000_0000);
        assert!(!tie_lo.flags.vx_cvi && tie_lo.flags.fi);

        let sat_lo = to_i32((-2_147_483_648.5f64).to_bits(), RoundMode::TowardNegInf);
        assert_eq!(sat_lo.value, 0x8000_0000);
        assert!(sat_lo.flags.vx_cvi && sat_lo.invalid_op);

        let nan_i32 = to_i32(DEFAULT_QNAN, RoundMode::NearestEven);
        assert_eq!(nan_i32.value, 0x8000_0000);
        assert!(nan_i32.flags.vx_cvi && nan_i32.invalid_op);

        // 8. lfs / stfs roundtrip including binary32 subnormals and NaN payload.
        for &w in &[
            0x0000_0000u32,
            0x8000_0000,
            0x0000_0001, // min f32 subnormal
            0x007F_FFFF, // max f32 subnormal
            0x0080_0000, // min f32 normal
            0x3F80_0000, // 1.0
            0x7F7F_FFFF, // max f32
            0x7F80_0000, // +Inf
            0x7FC1_2345, // QNaN with payload
        ] {
            let widened = f32_to_f64_load(w);
            assert_eq!(f64_to_f32_store(widened), w, "roundtrip {w:#010x}");
        }
    }
}
