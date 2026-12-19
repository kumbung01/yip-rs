#[cfg(target_arch = "arm")]
mod central;
#[cfg(target_arch = "arm")]
mod peripheral;

#[cfg(target_arch = "arm")]
pub(crate) use central::Nrf52CentralClock;
#[cfg(target_arch = "arm")]
pub(crate) use peripheral::Nrf52PeripheralClock;

#[cfg(target_arch = "arm")]
use embassy_nrf::{
    Peri,
    timer::{Instance as TimerInstance, Timer},
};

use super::rtc_ratio::RtcRatio;
use crate::config::*;
use fixed::types::U32F32;

/// RTC Q32.32. Only 24 integer bits are used by the hardware counter.
pub(crate) type Timestamp = U32F32;
pub(crate) const TIMESTAMP_MASK: u64 = ((RTC_MASK as u64) << 32) | u32::MAX as u64;

#[cfg(target_arch = "arm")]
pub(crate) type Timing = crate::hardware::api::clock::Timing<Timestamp>;

/// The 1 MHz TIMER both roles time a slot with.
#[cfg(target_arch = "arm")]
fn slot_timer<T: TimerInstance>(timer: Peri<'static, T>) -> Timer<'static> {
    let mut timer = Timer::new(timer);
    timer.set_frequency(TIMER_FREQUENCY_MODE);
    timer.regs().bitmode().write(|w| {
        w.set_bitmode(TIMER_BITMODE);
    });
    timer
}

/// A TIMER capture is relative to the RTC edge, not the scheduled RX fraction.
pub(crate) fn captured_timestamp(start: Timestamp, timer_ticks: u32, ratio: RtcRatio) -> Timestamp {
    let time = start.int() + ratio.timer_to_rtc(timer_ticks);
    Timestamp::from_bits(time.to_bits() & TIMESTAMP_MASK)
}

pub(crate) fn rx_margin_us(elapsed_us: u32, loop_us: u32, relative_clock_ppm: u32) -> u32 {
    let horizon = elapsed_us + 4 * loop_us + 2_000;
    BASE_RX_MARGIN_US + (horizon * relative_clock_ppm).div_ceil(1_000_000)
}
