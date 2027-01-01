use fixed::types::U32F32;

/// Ratio denominator: 500 ms at the unprescaled 32.768 kHz RTC.
pub(crate) const CALIBRATION_RTC_TICKS: u32 = 16_384;

/// Interval actually measured: 125 ms, with TIMER at 16 MHz instead of 1 MHz.
pub(crate) const CAPTURE_RTC_TICKS: u32 = 4_096;
pub(crate) const CAPTURE_TICKS_PER_US: u32 = 16;

/// 16x the rate over 1/4 of the interval counts 4x the 1 MHz, 500 ms ticks.
const CAPTURE_DIVISOR: u32 = CAPTURE_TICKS_PER_US * CAPTURE_RTC_TICKS / CALIBRATION_RTC_TICKS;

/// Convert between the 1 MHz TIMER and RTC time in unsigned Q32.32.
#[derive(Clone, Copy)]
pub(crate) struct RtcRatio {
    measured: u32,
    rtc_per_timer_q32: u32,
}

impl RtcRatio {
    pub(crate) const fn nominal() -> Self {
        Self::from_ticks(500_000)
    }

    /// TIMER ticks measured over the calibration interval (tests only; the
    /// field stays private so it cannot diverge from the derived coefficient).
    #[cfg(test)]
    pub(crate) fn measured_ticks(self) -> u32 {
        self.measured
    }

    const fn from_ticks(measured: u32) -> Self {
        // Only calibration divides by the measured value. Round the coefficient
        // to nearest; runtime conversion is a single 32 x 32 -> 64 bit product.
        let numerator = (CALIBRATION_RTC_TICKS as u64) << 32;
        Self {
            measured,
            rtc_per_timer_q32: ((numerator + measured as u64 / 2) / measured as u64) as u32,
        }
    }

    /// 16 MHz TIMER ticks captured over `CAPTURE_RTC_TICKS`, rounded to the
    /// 1 MHz ticks of the full calibration interval.
    pub(crate) fn from_capture(ticks: u32) -> Option<Self> {
        Self::measured(ticks.checked_add(CAPTURE_DIVISOR / 2)? / CAPTURE_DIVISOR)
    }

    /// 1 MHz TIMER ticks over `CALIBRATION_RTC_TICKS`.
    pub(crate) fn measured(ticks: u32) -> Option<Self> {
        // Reject a missing/misconfigured clock.
        (450_000..=550_000)
            .contains(&ticks)
            .then(|| Self::from_ticks(ticks))
    }

    /// Raw TIMER ticks (1 us each) to RTC ticks with 32 fractional bits.
    pub(crate) fn timer_to_rtc(self, ticks: u32) -> U32F32 {
        U32F32::from_bits(ticks as u64 * self.rtc_per_timer_q32 as u64)
    }

    /// Whole RTC ticks to TIMER ticks, rounding down. Intervals fit the 24-bit RTC.
    pub(crate) fn rtc_to_timer(self, ticks: u32) -> u32 {
        debug_assert!(ticks <= 0x00ff_ffff);
        (ticks as u64 * self.measured as u64 / CALIBRATION_RTC_TICKS as u64) as u32
    }

    /// The low 32 bits of RTC Q32.32 to TIMER ticks, rounded to nearest.
    pub(crate) fn fraction_to_timer(self, fraction: u32) -> u32 {
        // measured / 2^14 TIMER ticks per RTC tick, fraction / 2^32 RTC ticks.
        ((fraction as u64 * self.measured as u64 + (1 << 45)) >> 46) as u32
    }
}
