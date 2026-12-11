//! Generic `W65C22` / Apple VIA Cell peripheral interface (`W65C22`, `APPLE-VIA`).
//!
//! Implements the 16 byte-wide VIA registers (`0x0..=0xF`), bidirectional `Port A`/`Port B` data
//! and direction registers, `783.36 kHz` (`C16M / 20`) `Timer 1` (one-shot and free-run) and
//! `Timer 2` (one-shot), external-`CB1` shift register hooks, `IFR`/`IER` interrupt aggregation,
//! and level-triggered [`IrqSink`] output. Board-specific register strides (such as Heathrow's
//! 512-byte spacing) are decoded by the enclosing chip.
//!
//! # Unimplemented Hardware Scope
//!
//! - **`Timer 1` `PB7` square-wave/one-shot pin output** (`ACR[7]`): `ACR[7]` is stored and read
//!   back, but `Timer 1` timeouts do not toggle `PB7`.
//! - **`Timer 2` pulse counting on `PB6`** (`ACR[5]`): Omitted in Apple's VIA Cell
//!   (`APPLE-VIA §8.2`); `Timer 2` runs strictly as a one-shot interval timer.
//! - **Internal shift-register clocks (`T2` / `PHI2`)**: Apple's VIA Cell supports only external
//!   `CB1` shift modes (`000`, `011`, `111`, `APPLE-VIA §9.0`); internal `T2`/`PHI2` shift rates
//!   and free-running `SR` mode (`100`) are not modeled.
//! - **Port input latching and handshake pulse outputs**: `ACR[1:0]` input latching and `PCR`
//!   pulse/handshake output waveforms on `CA2`/`CB2` are not simulated (`PCR` is retained for
//!   readback and independent-interrupt clearing checks).

use std::sync::Arc;

use rustyppc_core::irq::{IrqId, IrqSink};
use rustyppc_core::snapshot::{
    SnapshotError, SnapshotReader, SnapshotResult, SnapshotWriter, Snapshotable,
};
use rustyppc_core::time::VirtTime;

/// Standard Macintosh VIA timer clock (`C16M / 20 = 15.6672 MHz / 20`, `APPLE-VIA Figure 11`).
pub const VIA_CLOCK_HZ: u64 = 783_360;

/// VIA register indices (`RS3..RS0`, `W65C22 Table 2-1`).
pub mod reg {
    pub const ORB: u8 = 0x0;
    pub const ORA: u8 = 0x1;
    pub const DDRB: u8 = 0x2;
    pub const DDRA: u8 = 0x3;
    pub const T1C_L: u8 = 0x4;
    pub const T1C_H: u8 = 0x5;
    pub const T1L_L: u8 = 0x6;
    pub const T1L_H: u8 = 0x7;
    pub const T2C_L: u8 = 0x8;
    pub const T2C_H: u8 = 0x9;
    pub const SR: u8 = 0xA;
    pub const ACR: u8 = 0xB;
    pub const PCR: u8 = 0xC;
    pub const IFR: u8 = 0xD;
    pub const IER: u8 = 0xE;
    pub const ORA_NH: u8 = 0xF;
}

/// `IFR` / `IER` bitmasks (`W65C22`, `APPLE-VIA Figure 9 & 10`).
pub mod irq_bit {
    pub const CA2: u8 = 1 << 0;
    pub const CA1: u8 = 1 << 1;
    pub const SR: u8 = 1 << 2;
    pub const CB2: u8 = 1 << 3;
    pub const CB1: u8 = 1 << 4;
    pub const T2: u8 = 1 << 5;
    pub const T1: u8 = 1 << 6;
    pub const ANY: u8 = 1 << 7;
}

const ACR_T1_CONTINUOUS: u8 = 1 << 6;
const ACR_SR_MODE_MASK: u8 = 0x1C;
const ACR_SR_DIR_OUT: u8 = 1 << 4;

/// `W65C22` / Apple VIA Cell chip state.
pub struct Via6522 {
    ora: u8,
    orb: u8,
    ddra: u8,
    ddrb: u8,
    ext_in_a: u8,
    ext_in_b: u8,
    t1_latch: u16,
    t1_counter: u16,
    t1_armed: bool,
    t2_latch_l: u8,
    t2_counter: u16,
    t2_armed: bool,
    sr: u8,
    acr: u8,
    pcr: u8,
    ifr: u8,
    ier: u8,
    last_tick: u64,
    irq_sink: Option<Arc<dyn IrqSink>>,
    irq_id: IrqId,
}

impl Via6522 {
    pub fn new(irq_sink: Option<Arc<dyn IrqSink>>, irq_id: IrqId) -> Self {
        let via = Self {
            ora: 0,
            orb: 0,
            ddra: 0,
            ddrb: 0,
            ext_in_a: 0xFF,
            ext_in_b: 0xFF,
            t1_latch: 0xFFFF,
            t1_counter: 0xFFFF,
            t1_armed: false,
            t2_latch_l: 0xFF,
            t2_counter: 0xFFFF,
            t2_armed: false,
            sr: 0,
            acr: 0,
            pcr: 0,
            ifr: 0,
            ier: 0,
            last_tick: 0,
            irq_sink,
            irq_id,
        };
        via.update_irq();
        via
    }

    pub fn reset(&mut self, now: VirtTime) {
        self.ora = 0;
        self.orb = 0;
        self.ddra = 0;
        self.ddrb = 0;
        self.ext_in_a = 0xFF;
        self.ext_in_b = 0xFF;
        self.t1_latch = 0xFFFF;
        self.t1_counter = 0xFFFF;
        self.t1_armed = false;
        self.t2_latch_l = 0xFF;
        self.t2_counter = 0xFFFF;
        self.t2_armed = false;
        self.sr = 0;
        self.acr = 0;
        self.pcr = 0;
        self.ifr = 0;
        self.ier = 0;
        self.last_tick = ns_to_via_ticks(now);
        self.update_irq();
    }

    /// Advances `Timer 1` and `Timer 2` counters to `now` and updates the output IRQ line.
    pub fn tick(&mut self, now: VirtTime) {
        let cur_tick = ns_to_via_ticks(now);
        if cur_tick <= self.last_tick {
            return;
        }
        let delta = cur_tick - self.last_tick;
        self.last_tick = cur_tick;

        self.advance_t1(delta);
        self.advance_t2(delta);
        self.update_irq();
    }

    /// Returns the earliest `VirtTime` at which an armed `Timer 1` or `Timer 2` will time out.
    pub fn next_deadline(&self, now: VirtTime) -> Option<VirtTime> {
        let mut earliest: Option<u64> = None;

        if self.t1_armed {
            let rem = u64::from(self.t1_counter) + 1;
            let target = self.last_tick.saturating_add(rem);
            earliest = Some(earliest.map_or(target, |e| e.min(target)));
        }
        if self.t2_armed {
            let rem = u64::from(self.t2_counter) + 1;
            let target = self.last_tick.saturating_add(rem);
            earliest = Some(earliest.map_or(target, |e| e.min(target)));
        }

        earliest.map(|tick| VirtTime::from_nanos(via_ticks_to_ns_ceil(tick)).max(now))
    }

    /// Reads VIA register `reg & 0xF` at `now`, honoring clear-on-read `IFR` side effects
    /// (`APPLE-VIA Figure 7 & 9`).
    pub fn read_reg(&mut self, register: u8, now: VirtTime) -> u8 {
        self.tick(now);
        let value = match register & 0x0F {
            reg::ORB => {
                self.clear_ifr(irq_bit::CB1);
                if !self.cb2_independent_irq() {
                    self.clear_ifr(irq_bit::CB2);
                }
                self.port_b_pins()
            }
            reg::ORA => {
                self.clear_ifr(irq_bit::CA1);
                if !self.ca2_independent_irq() {
                    self.clear_ifr(irq_bit::CA2);
                }
                self.port_a_pins()
            }
            reg::DDRB => self.ddrb,
            reg::DDRA => self.ddra,
            reg::T1C_L => {
                self.clear_ifr(irq_bit::T1);
                (self.t1_counter & 0xFF) as u8
            }
            reg::T1C_H => (self.t1_counter >> 8) as u8,
            reg::T1L_L => (self.t1_latch & 0xFF) as u8,
            reg::T1L_H => (self.t1_latch >> 8) as u8,
            reg::T2C_L => {
                self.clear_ifr(irq_bit::T2);
                (self.t2_counter & 0xFF) as u8
            }
            reg::T2C_H => (self.t2_counter >> 8) as u8,
            reg::SR => {
                self.clear_ifr(irq_bit::SR);
                self.sr
            }
            reg::ACR => self.acr,
            reg::PCR => self.pcr,
            reg::IFR => self.ifr_value(),
            reg::IER => self.ier | irq_bit::ANY,
            reg::ORA_NH => self.port_a_pins(),
            _ => 0,
        };
        self.update_irq();
        value
    }

    /// Writes `value` to VIA register `reg & 0xF` at `now` (`APPLE-VIA Figure 7, 9, 10`).
    pub fn write_reg(&mut self, register: u8, value: u8, now: VirtTime) {
        self.tick(now);
        match register & 0x0F {
            reg::ORB => {
                self.orb = value;
                self.clear_ifr(irq_bit::CB1);
                if !self.cb2_independent_irq() {
                    self.clear_ifr(irq_bit::CB2);
                }
            }
            reg::ORA => {
                self.ora = value;
                self.clear_ifr(irq_bit::CA1);
                if !self.ca2_independent_irq() {
                    self.clear_ifr(irq_bit::CA2);
                }
            }
            reg::DDRB => self.ddrb = value,
            reg::DDRA => self.ddra = value,
            reg::T1C_L | reg::T1L_L => {
                self.t1_latch = (self.t1_latch & 0xFF00) | u16::from(value);
            }
            reg::T1C_H => {
                self.t1_latch = (self.t1_latch & 0x00FF) | (u16::from(value) << 8);
                self.t1_counter = self.t1_latch;
                self.t1_armed = true;
                self.clear_ifr(irq_bit::T1);
            }
            reg::T1L_H => {
                self.t1_latch = (self.t1_latch & 0x00FF) | (u16::from(value) << 8);
                self.clear_ifr(irq_bit::T1);
            }
            reg::T2C_L => {
                self.t2_latch_l = value;
            }
            reg::T2C_H => {
                self.t2_counter = (u16::from(value) << 8) | u16::from(self.t2_latch_l);
                self.t2_armed = true;
                self.clear_ifr(irq_bit::T2);
            }
            reg::SR => {
                self.sr = value;
                self.clear_ifr(irq_bit::SR);
            }
            reg::ACR => {
                self.acr = value;
            }
            reg::PCR => {
                self.pcr = value;
            }
            reg::IFR => {
                // Bit 7 is read-only; bits 6:0 are write-1-to-clear (`APPLE-VIA §10.0`).
                self.ifr &= !(value & 0x7F);
            }
            reg::IER => {
                // Bit 7 selects set (1) vs clear (0) for bits 6:0 (`APPLE-VIA Figure 10`).
                if (value & irq_bit::ANY) != 0 {
                    self.ier |= value & 0x7F;
                } else {
                    self.ier &= !(value & 0x7F);
                }
            }
            reg::ORA_NH => {
                self.ora = value;
            }
            _ => {}
        }
        self.update_irq();
    }

    /// Returns effective Port A pin levels (`ORA` for outputs, external inputs for inputs).
    pub fn port_a_pins(&self) -> u8 {
        (self.ora & self.ddra) | (self.ext_in_a & !self.ddra)
    }

    /// Returns effective Port B pin levels (`ORB` for outputs, external inputs for inputs).
    pub fn port_b_pins(&self) -> u8 {
        (self.orb & self.ddrb) | (self.ext_in_b & !self.ddrb)
    }

    /// Updates external input pins driving `Port A`.
    pub fn set_input_a(&mut self, value: u8) {
        self.ext_in_a = value;
    }

    /// Updates external input pins driving `Port B`.
    pub fn set_input_b(&mut self, value: u8) {
        self.ext_in_b = value;
    }

    /// Updates a single external input bit on `Port B`.
    pub fn set_input_b_bit(&mut self, bit: u8, high: bool) {
        let mask = 1u8 << (bit & 7);
        if high {
            self.ext_in_b |= mask;
        } else {
            self.ext_in_b &= !mask;
        }
    }

    /// Returns `true` when `ACR[4]` selects shift-out mode (host to external device).
    pub fn sr_direction_out(&self) -> bool {
        (self.acr & ACR_SR_DIR_OUT) != 0
    }

    /// Returns the 3-bit `ACR[4:2]` shift-register mode field.
    pub fn sr_mode(&self) -> u8 {
        (self.acr & ACR_SR_MODE_MASK) >> 2
    }

    pub fn sr_value(&self) -> u8 {
        self.sr
    }

    /// Completes an external `CB1` shift-in by loading `byte` into `SR` and setting `IFR[2]`.
    ///
    /// Does not set `IFR[2]` if the shift register is disabled (`ACR[4:2] == 000`, `APPLE-VIA §9.1`).
    pub fn load_sr_from_external(&mut self, byte: u8) {
        self.sr = byte;
        if self.sr_mode() != 0 {
            self.ifr |= irq_bit::SR;
            self.update_irq();
        }
    }

    /// Completes an external `CB1` shift-out by raising `IFR[2]` when `SR` is enabled.
    pub fn complete_sr_shift(&mut self) {
        if self.sr_mode() != 0 {
            self.ifr |= irq_bit::SR;
            self.update_irq();
        }
    }

    /// Latches one or more `IFR[6:0]` edge/event flags (such as `CA1` or `CB1`) and updates IRQ.
    pub fn set_ifr_bits(&mut self, bits: u8) {
        self.ifr |= bits & 0x7F;
        self.update_irq();
    }

    pub fn is_irq_asserted(&self) -> bool {
        (self.ifr & self.ier & 0x7F) != 0
    }

    fn ifr_value(&self) -> u8 {
        let active = self.ifr & 0x7F;
        if (active & self.ier) != 0 {
            active | irq_bit::ANY
        } else {
            active
        }
    }

    fn clear_ifr(&mut self, bits: u8) {
        self.ifr &= !(bits & 0x7F);
    }

    fn ca2_independent_irq(&self) -> bool {
        let mode = (self.pcr >> 1) & 0x07;
        mode == 0b001 || mode == 0b011
    }

    fn cb2_independent_irq(&self) -> bool {
        let mode = (self.pcr >> 5) & 0x07;
        mode == 0b001 || mode == 0b011
    }

    fn advance_t1(&mut self, delta: u64) {
        let continuous = (self.acr & ACR_T1_CONTINUOUS) != 0;
        let cur = u64::from(self.t1_counter);
        if delta <= cur {
            self.t1_counter = (cur - delta) as u16;
            return;
        }

        // Crossed zero at least once.
        if self.t1_armed {
            self.ifr |= irq_bit::T1;
            if !continuous {
                self.t1_armed = false;
            }
        }

        let rem_after_zero = delta - cur - 1;
        if continuous {
            // Free-run counts `latch..=0` (period = latch + 1 ticks) and reloads `t1_latch`.
            let period = u64::from(self.t1_latch) + 1;
            let offset = rem_after_zero % period;
            self.t1_counter = (period - 1 - offset) as u16;
        } else {
            self.t1_counter = 0xFFFFu16.wrapping_sub((rem_after_zero & 0xFFFF) as u16);
        }
    }

    fn advance_t2(&mut self, delta: u64) {
        let cur = u64::from(self.t2_counter);
        if delta <= cur {
            self.t2_counter = (cur - delta) as u16;
            return;
        }
        if self.t2_armed {
            self.ifr |= irq_bit::T2;
            self.t2_armed = false;
        }
        let rem_after_zero = delta - cur - 1;
        self.t2_counter = 0xFFFFu16.wrapping_sub((rem_after_zero & 0xFFFF) as u16);
    }

    fn update_irq(&self) {
        if let Some(sink) = &self.irq_sink {
            sink.set_level(self.irq_id, self.is_irq_asserted());
        }
    }
}

fn ns_to_via_ticks(time: VirtTime) -> u64 {
    ((u128::from(time.as_nanos()) * u128::from(VIA_CLOCK_HZ)) / 1_000_000_000u128) as u64
}

fn via_ticks_to_ns_ceil(ticks: u64) -> u64 {
    let num = u128::from(ticks) * 1_000_000_000u128;
    let den = u128::from(VIA_CLOCK_HZ);
    num.div_ceil(den) as u64
}

impl Snapshotable for Via6522 {
    fn snapshot_id(&self) -> &'static str {
        "pmu.via6522"
    }

    fn save_state(&self, writer: &mut dyn SnapshotWriter) -> SnapshotResult<()> {
        writer.write_u8(self.ora)?;
        writer.write_u8(self.orb)?;
        writer.write_u8(self.ddra)?;
        writer.write_u8(self.ddrb)?;
        writer.write_u8(self.ext_in_a)?;
        writer.write_u8(self.ext_in_b)?;
        writer.write_u16(self.t1_latch)?;
        writer.write_u16(self.t1_counter)?;
        writer.write_bool(self.t1_armed)?;
        writer.write_u8(self.t2_latch_l)?;
        writer.write_u16(self.t2_counter)?;
        writer.write_bool(self.t2_armed)?;
        writer.write_u8(self.sr)?;
        writer.write_u8(self.acr)?;
        writer.write_u8(self.pcr)?;
        writer.write_u8(self.ifr)?;
        writer.write_u8(self.ier)?;
        writer.write_u64(self.last_tick)
    }

    fn load_state(&mut self, version: u32, reader: &mut dyn SnapshotReader) -> SnapshotResult<()> {
        if version != self.snapshot_version() {
            return Err(SnapshotError::VersionMismatch {
                id: self.snapshot_id(),
                expected: self.snapshot_version(),
                found: version,
            });
        }
        self.ora = reader.read_u8()?;
        self.orb = reader.read_u8()?;
        self.ddra = reader.read_u8()?;
        self.ddrb = reader.read_u8()?;
        self.ext_in_a = reader.read_u8()?;
        self.ext_in_b = reader.read_u8()?;
        self.t1_latch = reader.read_u16()?;
        self.t1_counter = reader.read_u16()?;
        self.t1_armed = reader.read_bool()?;
        self.t2_latch_l = reader.read_u8()?;
        self.t2_counter = reader.read_u16()?;
        self.t2_armed = reader.read_bool()?;
        self.sr = reader.read_u8()?;
        self.acr = reader.read_u8()?;
        self.pcr = reader.read_u8()?;
        self.ifr = reader.read_u8()? & 0x7F;
        self.ier = reader.read_u8()? & 0x7F;
        self.last_tick = reader.read_u64()?;
        self.update_irq();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::irq::heathrow::{HeathrowIrq, line};
    use rustyppc_core::endian::AccessSize;
    use rustyppc_core::irq::{CpuId, InterruptController};

    #[test]
    fn timer1_oneshot_freerun_ier_and_irq_assertion() {
        let pic = Arc::new(HeathrowIrq::new());
        let mut via = Via6522::new(Some(pic.clone()), line::VIA_CUDA);
        let t0 = VirtTime::ZERO;

        // Enable T1 interrupt via IER (bit 7 = 1 -> set).
        via.write_reg(reg::IER, irq_bit::ANY | irq_bit::T1, t0);
        assert_eq!(via.read_reg(reg::IER, t0), irq_bit::ANY | irq_bit::T1);
        pic.write_reg(0x24, AccessSize::U32, 1 << 18).unwrap();

        // Program T1 one-shot for 100 VIA ticks (~127.66 us).
        via.write_reg(reg::T1C_L, 100, t0);
        via.write_reg(reg::T1C_H, 0, t0);
        let deadline = via.next_deadline(t0).expect("T1 deadline");
        assert!(!pic.is_pending_for(CpuId(0)));

        // Advance to deadline -> IFR[6] + IFR[7] and Heathrow IRQ 18 assert.
        via.tick(deadline);
        assert_eq!(via.read_reg(reg::IFR, deadline), irq_bit::ANY | irq_bit::T1);
        assert!(pic.is_pending_for(CpuId(0)));

        // Reading T1C-L clears IFR[6] and lowers the VIA IRQ 18 wire (LEVELS bit 18 -> 0).
        let _ = via.read_reg(reg::T1C_L, deadline);
        assert_eq!(via.read_reg(reg::IFR, deadline), 0);
        assert_eq!(pic.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << 18), 0);
        pic.write_reg(0x28, AccessSize::U32, 1 << 18).unwrap();
        assert!(!pic.is_pending_for(CpuId(0)));

        // Free-run mode reloads automatically and fires again on the next period.
        via.write_reg(reg::ACR, ACR_T1_CONTINUOUS, deadline);
        via.write_reg(reg::T1C_L, 50, deadline);
        via.write_reg(reg::T1C_H, 0, deadline);
        let d1 = via.next_deadline(deadline).expect("free-run deadline 1");
        via.tick(d1);
        assert!(pic.is_pending_for(CpuId(0)));
        via.write_reg(reg::IFR, irq_bit::T1, d1);
        assert_eq!(pic.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << 18), 0);
        pic.write_reg(0x28, AccessSize::U32, 1 << 18).unwrap();
        assert!(!pic.is_pending_for(CpuId(0)));

        let d2 = via.next_deadline(d1).expect("free-run deadline 2");
        assert!(d2 > d1);
        via.tick(d2);
        assert!(pic.is_pending_for(CpuId(0)));

        // Clear T1 enable via IER (bit 7 = 0 -> clear) lowers the VIA IRQ 18 wire.
        via.write_reg(reg::IER, irq_bit::T1, d2);
        assert_eq!(via.read_reg(reg::IER, d2), irq_bit::ANY);
        assert_eq!(pic.read_reg(0x2C, AccessSize::U32).unwrap() & (1 << 18), 0);
        pic.write_reg(0x28, AccessSize::U32, 1 << 18).unwrap();
        assert!(!pic.is_pending_for(CpuId(0)));
    }

    #[test]
    fn deadline_does_not_drift_and_max_latch_freerun_reloads_cleanly() {
        let mut via = Via6522::new(None, line::VIA_CUDA);
        let t0 = VirtTime::ZERO;

        // Free-run with maximum latch 0xFFFF reloads to 0xFFFF without u16 wraparound.
        via.write_reg(reg::ACR, ACR_T1_CONTINUOUS, t0);
        via.write_reg(reg::T1C_L, 0xFF, t0);
        via.write_reg(reg::T1C_H, 0xFF, t0);

        let d0 = via.next_deadline(t0).expect("deadline at t0");
        let midway = VirtTime::from_nanos(d0.as_nanos() / 2);
        // Querying next_deadline before calling tick() must keep the exact same deadline.
        assert_eq!(via.next_deadline(midway), Some(d0));
        // Querying past the deadline clamps to `now` (immediately overdue).
        let overdue = d0.saturating_add(5_000);
        assert_eq!(via.next_deadline(overdue), Some(overdue));

        via.tick(d0);
        assert_ne!(via.read_reg(reg::IFR, d0) & irq_bit::T1, 0);
        assert_eq!(via.read_reg(reg::T1C_L, d0), 0xFF);
        assert_eq!(via.read_reg(reg::T1C_H, d0), 0xFF);

        // T2 one-shot fires once and keeps rolling over without re-arming IFR[5].
        via.write_reg(reg::T2C_L, 10, d0);
        via.write_reg(reg::T2C_H, 0, d0);
        let t2_done = via.next_deadline(d0).expect("T2 deadline");
        via.tick(t2_done);
        assert_ne!(via.read_reg(reg::IFR, t2_done) & irq_bit::T2, 0);
        let _ = via.read_reg(reg::T2C_L, t2_done);
        assert_eq!(via.read_reg(reg::IFR, t2_done) & irq_bit::T2, 0);
        // Advance far past full 16-bit rollover (~100 ms): T2 must not re-fire.
        let later = t2_done.saturating_add(100_000_000);
        via.tick(later);
        assert_eq!(via.read_reg(reg::IFR, later) & irq_bit::T2, 0);
    }
}
