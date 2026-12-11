//! Host wall-clock to Macintosh-epoch (`1904-01-01`) RTC initialization helpers.
//!
//! Sampling the host clock once at VM power-on preserves fully deterministic `VirtTime`
//! progression once the guest starts executing.

use std::time::{SystemTime, UNIX_EPOCH};

/// Seconds between the Macintosh epoch (`1904-01-01 00:00:00 UTC`) and the Unix epoch
/// (`1970-01-01 00:00:00 UTC`).
pub const UNIX_TO_MAC_EPOCH_SECS: i64 = 2_082_844_800;

/// Host clock reference used to seed a guest's real-time clock at boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RtcClockMode {
    /// Seed the guest RTC with host UTC (standard for `Mac OS X`).
    #[default]
    HostUtc,
    /// Seed the guest RTC with host local time (standard for Classic `Mac OS`).
    HostLocal,
}

impl RtcClockMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::HostUtc => "utc",
            Self::HostLocal => "local",
        }
    }

    pub fn parse(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "utc" | "host-utc" => Some(Self::HostUtc),
            "local" | "host-local" => Some(Self::HostLocal),
            _ => None,
        }
    }
}

/// Converts signed Unix epoch seconds into saturated unsigned 32-bit Macintosh epoch seconds.
pub const fn unix_to_mac_epoch_secs(unix_secs: i64) -> u32 {
    let mac = unix_secs.saturating_add(UNIX_TO_MAC_EPOCH_SECS);
    if mac <= 0 {
        0
    } else if mac >= u32::MAX as i64 {
        u32::MAX
    } else {
        mac as u32
    }
}

/// Returns the current host timestamp in Macintosh epoch seconds according to `mode`.
pub fn current_mac_epoch_secs(mode: RtcClockMode) -> u32 {
    let unix_secs = match SystemTime::now().duration_since(UNIX_EPOCH) {
        Ok(d) => d.as_secs().min(i64::MAX as u64) as i64,
        Err(e) => -(e.duration().as_secs().min(i64::MAX as u64) as i64),
    };
    let adjusted = match mode {
        RtcClockMode::HostUtc => unix_secs,
        RtcClockMode::HostLocal => unix_secs.saturating_add(host_local_utc_offset_secs(unix_secs)),
    };
    unix_to_mac_epoch_secs(adjusted)
}

#[cfg(windows)]
fn host_local_utc_offset_secs(_unix_secs: i64) -> i64 {
    #[repr(C)]
    #[derive(Default)]
    struct SystemTimeWin {
        year: u16,
        month: u16,
        day_of_week: u16,
        day: u16,
        hour: u16,
        minute: u16,
        second: u16,
        milliseconds: u16,
    }

    #[repr(C)]
    struct TimeZoneInformation {
        bias: i32,
        standard_name: [u16; 32],
        standard_date: SystemTimeWin,
        standard_bias: i32,
        daylight_name: [u16; 32],
        daylight_date: SystemTimeWin,
        daylight_bias: i32,
    }

    const TIME_ZONE_ID_STANDARD: u32 = 1;
    const TIME_ZONE_ID_DAYLIGHT: u32 = 2;
    const TIME_ZONE_ID_INVALID: u32 = u32::MAX;

    unsafe extern "system" {
        fn GetTimeZoneInformation(lp_time_zone_information: *mut TimeZoneInformation) -> u32;
    }

    let mut tzi = TimeZoneInformation {
        bias: 0,
        standard_name: [0; 32],
        standard_date: SystemTimeWin::default(),
        standard_bias: 0,
        daylight_name: [0; 32],
        daylight_date: SystemTimeWin::default(),
        daylight_bias: 0,
    };
    // SAFETY: `tzi` is a valid writable `TIME_ZONE_INFORMATION` buffer on the stack.
    let id = unsafe { GetTimeZoneInformation(&mut tzi) };
    if id == TIME_ZONE_ID_INVALID {
        return 0;
    }
    let total_bias_mins = match id {
        TIME_ZONE_ID_STANDARD => tzi.bias.saturating_add(tzi.standard_bias),
        TIME_ZONE_ID_DAYLIGHT => tzi.bias.saturating_add(tzi.daylight_bias),
        _ => tzi.bias,
    };
    // Windows defines `UTC = local + bias`, so `local - UTC = -bias`.
    -i64::from(total_bias_mins) * 60
}

#[cfg(unix)]
fn host_local_utc_offset_secs(unix_secs: i64) -> i64 {
    /// Leading ISO C / POSIX `struct tm` fields shared identically across Unix libcs, padded for
    /// platform-specific trailing fields (`tm_gmtoff`, `tm_zone`).
    #[repr(C)]
    struct PosixTm {
        tm_sec: i32,
        tm_min: i32,
        tm_hour: i32,
        tm_mday: i32,
        tm_mon: i32,
        tm_year: i32,
        tm_wday: i32,
        tm_yday: i32,
        tm_isdst: i32,
        _pad: [i64; 8],
    }

    unsafe extern "C" {
        fn localtime_r(timep: *const i64, result: *mut PosixTm) -> *mut PosixTm;
        fn gmtime_r(timep: *const i64, result: *mut PosixTm) -> *mut PosixTm;
    }

    fn tm_to_pseudo_secs(tm: &PosixTm) -> i64 {
        let mut y = i64::from(tm.tm_year) + 1900;
        let m = i64::from(tm.tm_mon) + 1;
        let d = i64::from(tm.tm_mday);
        if m <= 2 {
            y -= 1;
        }
        let era = y.div_euclid(400);
        let yoe = y.rem_euclid(400);
        let mp = if m > 2 { m - 3 } else { m + 9 };
        let doy = (153 * mp + 2) / 5 + d - 1;
        let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        let days = era * 146_097 + doe - 719_468;
        days * 86_400
            + i64::from(tm.tm_hour) * 3_600
            + i64::from(tm.tm_min) * 60
            + i64::from(tm.tm_sec)
    }

    let mut local = PosixTm {
        tm_sec: 0,
        tm_min: 0,
        tm_hour: 0,
        tm_mday: 0,
        tm_mon: 0,
        tm_year: 0,
        tm_wday: 0,
        tm_yday: 0,
        tm_isdst: 0,
        _pad: [0; 8],
    };
    let mut utc = PosixTm {
        tm_sec: 0,
        tm_min: 0,
        tm_hour: 0,
        tm_mday: 0,
        tm_mon: 0,
        tm_year: 0,
        tm_wday: 0,
        tm_yday: 0,
        tm_isdst: 0,
        _pad: [0; 8],
    };
    // SAFETY: `local` and `utc` are valid stack-allocated `struct tm` buffers with trailing padding.
    let ok = unsafe {
        !localtime_r(&unix_secs, &mut local).is_null() && !gmtime_r(&unix_secs, &mut utc).is_null()
    };
    if !ok {
        return 0;
    }
    tm_to_pseudo_secs(&local) - tm_to_pseudo_secs(&utc)
}

#[cfg(not(any(windows, unix)))]
fn host_local_utc_offset_secs(_unix_secs: i64) -> i64 {
    0
}

#[cfg(test)]
mod tests {
    use rustyppc_devices::pmu::cuda::DEFAULT_RTC_MAC_SECS;

    use super::*;

    #[test]
    fn epoch_conversion_matches_mac_and_unix_landmarks() {
        assert_eq!(unix_to_mac_epoch_secs(0), UNIX_TO_MAC_EPOCH_SECS as u32);
        // 1998-01-01 00:00:00 UTC in Unix time is 883_612_800.
        assert_eq!(unix_to_mac_epoch_secs(883_612_800), DEFAULT_RTC_MAC_SECS);
        assert_eq!(unix_to_mac_epoch_secs(-UNIX_TO_MAC_EPOCH_SECS - 10), 0);
        assert_eq!(unix_to_mac_epoch_secs(i64::MAX), u32::MAX);
    }

    #[test]
    fn mode_parse_and_host_clock_bounds() {
        assert_eq!(RtcClockMode::parse("utc"), Some(RtcClockMode::HostUtc));
        assert_eq!(RtcClockMode::parse("LOCAL"), Some(RtcClockMode::HostLocal));
        assert_eq!(RtcClockMode::parse("invalid"), None);

        let utc = current_mac_epoch_secs(RtcClockMode::HostUtc);
        let local = current_mac_epoch_secs(RtcClockMode::HostLocal);
        assert!(utc >= DEFAULT_RTC_MAC_SECS);
        let diff = (i64::from(local) - i64::from(utc)).abs();
        assert!(
            diff <= 14 * 3600 + 2,
            "unexpected local-vs-UTC offset: {diff}s"
        );
    }
}
