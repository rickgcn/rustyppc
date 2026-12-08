//! Virtual nanosecond timestamps and drift-free rational clock domains.

const NANOS_PER_SEC: u128 = 1_000_000_000;

/// Monotonic simulated time in nanoseconds since power-on.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct VirtTime(pub u64);

impl VirtTime {
    pub const ZERO: Self = Self(0);

    pub const fn from_nanos(ns: u64) -> Self {
        Self(ns)
    }

    pub const fn as_nanos(self) -> u64 {
        self.0
    }

    pub const fn saturating_add(self, delta_ns: u64) -> Self {
        Self(self.0.saturating_add(delta_ns))
    }

    /// Returns the elapsed nanoseconds `self - earlier`, or `None` if `self < earlier`.
    pub const fn checked_sub(self, earlier: Self) -> Option<u64> {
        self.0.checked_sub(earlier.0)
    }
}

/// Rational clock frequency (`hz_num / hz_den` Hz) for drift-free tick conversion.
///
/// Represents non-integer hardware clocks exactly (for example, `200_000_000 / 3` Hz
/// for a 66.67 MHz 60x bus or `50_000_000 / 3` Hz for its 16.67 MHz timebase).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockDomain {
    hz_num: u64,
    hz_den: u64,
}

impl ClockDomain {
    /// Creates a reduced rational frequency `hz_num / hz_den` Hz.
    ///
    /// Returns `None` if either component is zero.
    pub const fn new(hz_num: u64, hz_den: u64) -> Option<Self> {
        if hz_num == 0 || hz_den == 0 {
            return None;
        }
        let g = gcd_u64(hz_num, hz_den);
        Some(Self {
            hz_num: hz_num / g,
            hz_den: hz_den / g,
        })
    }

    pub const fn from_hz(hz: u64) -> Option<Self> {
        Self::new(hz, 1)
    }

    pub const fn hz_num(self) -> u64 {
        self.hz_num
    }

    pub const fn hz_den(self) -> u64 {
        self.hz_den
    }

    /// Returns the number of completed clock ticks at `time` (floor division),
    /// saturating at `u64::MAX`.
    pub const fn ticks_at(self, time: VirtTime) -> u64 {
        let num = (time.0 as u128) * (self.hz_num as u128);
        let den = (self.hz_den as u128) * NANOS_PER_SEC;
        let ticks = num / den;
        if ticks > u64::MAX as u128 {
            u64::MAX
        } else {
            ticks as u64
        }
    }

    /// Returns the earliest [`VirtTime`] at which `self.ticks_at(t) >= ticks`
    /// (ceiling division), saturating at `VirtTime(u64::MAX)`.
    ///
    /// Rounding up guarantees that scheduling a timer for tick `n` never wakes up
    /// one nanosecond early with `ticks_at(now) == n - 1`.
    pub const fn time_for_ticks(self, ticks: u64) -> VirtTime {
        let Some(tick_den) = (ticks as u128).checked_mul(self.hz_den as u128) else {
            return VirtTime(u64::MAX);
        };
        let Some(num) = tick_den.checked_mul(NANOS_PER_SEC) else {
            return VirtTime(u64::MAX);
        };
        let den = self.hz_num as u128;
        let q = num / den;
        let r = num % den;
        let ns = if r == 0 { q } else { q.saturating_add(1) };
        if ns > u64::MAX as u128 {
            VirtTime(u64::MAX)
        } else {
            VirtTime(ns as u64)
        }
    }

    /// Returns the earliest [`VirtTime`] at which the tick counter advances past `current_ticks`.
    pub const fn next_tick_time(self, current_ticks: u64) -> VirtTime {
        self.time_for_ticks(current_ticks.saturating_add(1))
    }
}

const fn gcd_u64(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        let rem = a % b;
        a = b;
        b = rem;
    }
    a
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn virt_time_arithmetic() {
        let t0 = VirtTime::from_nanos(100);
        let t1 = t0.saturating_add(50);
        assert_eq!(t1.as_nanos(), 150);
        assert_eq!(t1.checked_sub(t0), Some(50));
        assert_eq!(t0.checked_sub(t1), None);
        assert_eq!(VirtTime(u64::MAX).saturating_add(1), VirtTime(u64::MAX));
    }

    #[test]
    fn clock_domain_gcd_and_exact_periods() {
        assert_eq!(ClockDomain::new(0, 1), None);
        assert_eq!(ClockDomain::new(1, 0), None);

        // 66.666... MHz 60x bus (period = 15 ns exact).
        let bus = ClockDomain::new(400_000_000, 6).unwrap();
        assert_eq!(bus.hz_num(), 200_000_000);
        assert_eq!(bus.hz_den(), 3);
        assert_eq!(bus.time_for_ticks(1), VirtTime(15));
        assert_eq!(bus.ticks_at(VirtTime(15)), 1);
        assert_eq!(bus.ticks_at(VirtTime(14)), 0);

        // 16.666... MHz MPC750 timebase (period = 60 ns exact) over 10 hours.
        let tb = ClockDomain::new(50_000_000, 3).unwrap();
        let ten_hours_ns = 10u64 * 3600 * 1_000_000_000;
        let expected_ticks = 10u64 * 3600 * 50_000_000 / 3;
        assert_eq!(tb.ticks_at(VirtTime(ten_hours_ns)), expected_ticks);
        assert_eq!(tb.time_for_ticks(expected_ticks), VirtTime(ten_hours_ns));
    }

    #[test]
    fn clock_domain_ceiling_invariant_for_non_integer_periods() {
        // 3 Hz (333_333_333.333... ns), 44.1 kHz audio, 783.36 kHz VIA clock.
        for domain in [
            ClockDomain::from_hz(3).unwrap(),
            ClockDomain::from_hz(44_100).unwrap(),
            ClockDomain::from_hz(783_360).unwrap(),
        ] {
            for n in 1..=20 {
                let t = domain.time_for_ticks(n);
                assert!(
                    domain.ticks_at(t) >= n,
                    "tick {n} not reached at {t:?} for {domain:?}"
                );
                let prev = VirtTime(t.as_nanos() - 1);
                assert!(
                    domain.ticks_at(prev) < n,
                    "tick {n} already reached at {prev:?} for {domain:?}"
                );
            }
            assert_eq!(domain.next_tick_time(0), domain.time_for_ticks(1));
        }
    }
}
