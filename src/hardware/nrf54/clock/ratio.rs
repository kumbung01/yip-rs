use fixed::types::U52F12;

/// 500 ms of GRTC time, captured by the 1 MHz TIMER with HFXO running.
pub(crate) const CALIBRATION_US: u32 = 500_000;

#[derive(Clone, Copy)]
pub(crate) struct GrtcRatio {
    grtc_per_timer_q31: u32,
    timer_per_grtc_q31: u32,
}

impl GrtcRatio {
    pub(crate) const fn nominal() -> Self {
        Self::from_ticks(CALIBRATION_US)
    }

    const fn from_ticks(measured: u32) -> Self {
        Self {
            grtc_per_timer_q31: ((((CALIBRATION_US as u64) << 31) + measured as u64 / 2)
                / measured as u64) as u32,
            timer_per_grtc_q31: ((((measured as u64) << 31) + CALIBRATION_US as u64 / 2)
                / CALIBRATION_US as u64) as u32,
        }
    }

    pub(crate) fn measured(ticks: u32) -> Option<Self> {
        (450_000..=550_000)
            .contains(&ticks)
            .then(|| Self::from_ticks(ticks))
    }

    /// TIMER ticks to GRTC microseconds, retaining 12 fractional bits.
    pub(crate) fn timer_to_grtc(self, ticks: u32) -> U52F12 {
        U52F12::from_bits((ticks as u64 * self.grtc_per_timer_q31 as u64) >> 19)
    }

    /// Whole GRTC microseconds to TIMER ticks for bounded scheduling intervals.
    pub(crate) fn grtc_to_timer(self, ticks: u32) -> u32 {
        debug_assert!(ticks <= u32::MAX / 2);
        ((ticks as u64 * self.timer_per_grtc_q31 as u64) >> 31) as u32
    }
}
