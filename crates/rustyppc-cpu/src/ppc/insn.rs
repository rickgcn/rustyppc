//! Bitfield extraction wrapper for 32-bit `PowerPC` instruction words (`MPCFPE32B §4.2`).

/// Raw 32-bit `PowerPC` instruction word with zero-cost bitfield accessors.
///
/// Field positions follow the architectural MSB-0 numbering in `MPCFPE32B`.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Insn(pub u32);

impl Insn {
    /// Primary opcode (`bits 0..=5`).
    #[inline(always)]
    pub const fn opcd(self) -> u32 {
        (self.0 >> 26) & 0x3F
    }

    /// Destination/source GPR or FPR index (`rD`/`rS`/`frD`/`frS`, `bits 6..=10`).
    #[inline(always)]
    pub const fn rd(self) -> usize {
        ((self.0 >> 21) & 0x1F) as usize
    }

    /// Alias of [`Self::rd`] for store/source forms (`rS`/`frS`, `bits 6..=10`).
    #[inline(always)]
    pub const fn rs(self) -> usize {
        self.rd()
    }

    /// `rA`/`frA` register index (`bits 11..=15`).
    #[inline(always)]
    pub const fn ra(self) -> usize {
        ((self.0 >> 16) & 0x1F) as usize
    }

    /// `rB`/`frB` register index (`bits 16..=20`).
    #[inline(always)]
    pub const fn rb(self) -> usize {
        ((self.0 >> 11) & 0x1F) as usize
    }

    /// `frC` register index in A-form FP multiply-add instructions (`bits 21..=25`).
    #[inline(always)]
    pub const fn frc(self) -> usize {
        ((self.0 >> 6) & 0x1F) as usize
    }

    /// Branch options field (`BO`, `bits 6..=10`).
    #[inline(always)]
    pub const fn bo(self) -> u8 {
        ((self.0 >> 21) & 0x1F) as u8
    }

    /// Condition register bit index (`BI`, `bits 11..=15`).
    #[inline(always)]
    pub const fn bi(self) -> u8 {
        ((self.0 >> 16) & 0x1F) as u8
    }

    /// Trap condition bitmask (`TO`, `bits 6..=10`).
    #[inline(always)]
    pub const fn to(self) -> u8 {
        ((self.0 >> 21) & 0x1F) as u8
    }

    /// Target CR field (`crfD`, `bits 6..=8`).
    #[inline(always)]
    pub const fn crfd(self) -> u8 {
        ((self.0 >> 23) & 0x7) as u8
    }

    /// Source CR field (`crfS`, `bits 11..=13`).
    #[inline(always)]
    pub const fn crfs(self) -> u8 {
        ((self.0 >> 18) & 0x7) as u8
    }

    /// Compare length bit `L` (`bit 10`; must be `0` on 32-bit compares).
    #[inline(always)]
    pub const fn l_bit(self) -> bool {
        (self.0 & (1 << 21)) != 0
    }

    /// Target CR bit index (`crbD`, `bits 6..=10`).
    #[inline(always)]
    pub const fn crbd(self) -> u8 {
        ((self.0 >> 21) & 0x1F) as u8
    }

    /// First source CR bit index (`crbA`, `bits 11..=15`).
    #[inline(always)]
    pub const fn crba(self) -> u8 {
        ((self.0 >> 16) & 0x1F) as u8
    }

    /// Second source CR bit index (`crbB`, `bits 16..=20`).
    #[inline(always)]
    pub const fn crbb(self) -> u8 {
        ((self.0 >> 11) & 0x1F) as u8
    }

    /// CR field mask for `mtcrf` (`CRM`, `bits 12..=19`).
    #[inline(always)]
    pub const fn crm(self) -> u8 {
        ((self.0 >> 12) & 0xFF) as u8
    }

    /// Segment register index for `mfsr`/`mtsr` (`SR`, `bits 12..=15`).
    #[inline(always)]
    pub const fn sr(self) -> usize {
        ((self.0 >> 16) & 0xF) as usize
    }

    /// Shift amount (`SH`, `bits 16..=20`).
    #[inline(always)]
    pub const fn sh(self) -> u32 {
        (self.0 >> 11) & 0x1F
    }

    /// Rotate mask begin (`MB`, `bits 21..=25`).
    #[inline(always)]
    pub const fn mb(self) -> u32 {
        (self.0 >> 6) & 0x1F
    }

    /// Rotate mask end (`ME`, `bits 26..=30`).
    #[inline(always)]
    pub const fn me(self) -> u32 {
        (self.0 >> 1) & 0x1F
    }

    /// Raw split 10-bit SPR/TBR field (`bits 11..=20`) for [`crate::ppc::spr::decode_spr_field`].
    #[inline(always)]
    pub const fn spr_encoded(self) -> u32 {
        (self.0 >> 11) & 0x3FF
    }

    /// Unsigned 16-bit immediate (`UIMM`, `bits 16..=31`).
    #[inline(always)]
    pub const fn uimm(self) -> u16 {
        (self.0 & 0xFFFF) as u16
    }

    /// Sign-extended 16-bit immediate (`SIMM`/`d`, `bits 16..=31`).
    #[inline(always)]
    pub const fn simm(self) -> i32 {
        (self.0 as i16) as i32
    }

    /// Sign-extended 26-bit branch displacement (`LI || 0b00`, `bits 6..=29`).
    #[inline(always)]
    pub const fn li(self) -> i32 {
        (((self.0 & 0x03FF_FFFC) as i32) << 6) >> 6
    }

    /// Sign-extended 16-bit conditional branch displacement (`BD || 0b00`, `bits 16..=29`).
    #[inline(always)]
    pub const fn bd(self) -> i32 {
        ((self.0 & 0xFFFC) as i16) as i32
    }

    /// Absolute address bit (`AA`, `bit 30`).
    #[inline(always)]
    pub const fn aa(self) -> bool {
        (self.0 & 0x2) != 0
    }

    /// Link bit (`LK`, `bit 31`).
    #[inline(always)]
    pub const fn lk(self) -> bool {
        (self.0 & 0x1) != 0
    }

    /// Record bit (`Rc`, `bit 31`).
    #[inline(always)]
    pub const fn rc(self) -> bool {
        (self.0 & 0x1) != 0
    }

    /// Overflow enable bit (`OE`, `bit 21`).
    #[inline(always)]
    pub const fn oe(self) -> bool {
        (self.0 & (1 << 10)) != 0
    }

    /// 10-bit extended opcode for X/XL/XFX-form instructions (`bits 21..=30`).
    #[inline(always)]
    pub const fn xo10(self) -> u32 {
        (self.0 >> 1) & 0x3FF
    }

    /// 9-bit extended opcode for XO-form integer arithmetic (`bits 22..=30`).
    #[inline(always)]
    pub const fn xo9(self) -> u32 {
        (self.0 >> 1) & 0x1FF
    }

    /// 5-bit extended opcode for A-form floating-point instructions (`bits 26..=30`).
    #[inline(always)]
    pub const fn xo5(self) -> u32 {
        (self.0 >> 1) & 0x1F
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ppc::spr;

    #[test]
    fn decode_representative_instruction_fields() {
        // nop = ori 0, 0, 0
        let nop = Insn(0x6000_0000);
        assert_eq!(nop.opcd(), 24);
        assert_eq!(nop.rs(), 0);
        assert_eq!(nop.ra(), 0);
        assert_eq!(nop.uimm(), 0);

        // addi r3, r1, -16 -> opcd=14, rD=3, rA=1, SIMM=0xFFF0
        let addi = Insn((14 << 26) | (3 << 21) | (1 << 16) | 0xFFF0);
        assert_eq!(addi.opcd(), 14);
        assert_eq!(addi.rd(), 3);
        assert_eq!(addi.ra(), 1);
        assert_eq!(addi.simm(), -16);

        // bl -4 -> opcd=18, LI=-4, AA=0, LK=1
        let bl = Insn((18 << 26) | 0x03FF_FFFC | 1);
        assert_eq!(bl.opcd(), 18);
        assert_eq!(bl.li(), -4);
        assert!(!bl.aa());
        assert!(bl.lk());

        // bne- -8 -> opcd=16, BO=4, BI=2, BD=-8, AA=0, LK=0
        let bne = Insn((16 << 26) | (4 << 21) | (2 << 16) | 0xFFF8);
        assert_eq!(bne.bo(), 4);
        assert_eq!(bne.bi(), 2);
        assert_eq!(bne.bd(), -8);

        // mfspr r5, LR (SPR 8) -> opcd=31, rD=5, spr_enc=8<<5, xo10=339
        let mflr = Insn((31 << 26) | (5 << 21) | ((8 << 5) << 11) | (339 << 1));
        assert_eq!(mflr.opcd(), 31);
        assert_eq!(mflr.rd(), 5);
        assert_eq!(spr::decode_spr_field(mflr.spr_encoded()), spr::id::LR);
        assert_eq!(mflr.xo10(), 339);

        // rlwinm. r4, r3, 8, 16, 23 -> opcd=21, rS=3, rA=4, SH=8, MB=16, ME=23, Rc=1
        let rlwinm =
            Insn((21 << 26) | (3 << 21) | (4 << 16) | (8 << 11) | (16 << 6) | (23 << 1) | 1);
        assert_eq!(rlwinm.opcd(), 21);
        assert_eq!(rlwinm.rs(), 3);
        assert_eq!(rlwinm.ra(), 4);
        assert_eq!(rlwinm.sh(), 8);
        assert_eq!(rlwinm.mb(), 16);
        assert_eq!(rlwinm.me(), 23);
        assert!(rlwinm.rc());
    }
}
