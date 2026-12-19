#[cfg(target_arch = "arm")]
use core::marker::PhantomData;

#[cfg(target_arch = "arm")]
use embassy_nrf::{Peri, PeripheralType, peripherals, timer::Timer};

#[cfg(target_arch = "arm")]
use crate::config::*;

#[cfg(target_arch = "arm")]
mod central;
#[cfg(target_arch = "arm")]
mod peripheral;
#[path = "clock/ratio.rs"]
pub(crate) mod ratio;
#[cfg(target_arch = "arm")]
pub(crate) use central::Nrf54CentralClock;
#[cfg(target_arch = "arm")]
pub(crate) use peripheral::Nrf54PeripheralClock;
use ratio::GrtcRatio;

/*
 * Clock handles all timing related functions.
 */

#[cfg(target_arch = "arm")]
pub trait GrtcChannel: PeripheralType + 'static {
    const NUMBER: usize;
}

#[cfg(target_arch = "arm")]
macro_rules! impl_grtc_channels {
    ($($number:literal),* $(,)?) => {
        paste::paste! {
            $(
                impl GrtcChannel for peripherals::[<GRTC_CH $number>] {
                    const NUMBER: usize = $number;
                }
            )*
        }
    };
}

// CC11 belongs to Embassy's time driver; some HAL releases also hide CH1.
// Expose only channels available in both the released and local HAL.
#[cfg(target_arch = "arm")]
impl_grtc_channels!(0, 2, 3, 4, 5, 6, 7, 8, 9, 10);

#[cfg(target_arch = "arm")]
pub(crate) struct GrtcCc<'d> {
    number: usize,
    _p: PhantomData<&'d ()>,
}

#[cfg(target_arch = "arm")]
impl<'d> GrtcCc<'d> {
    pub fn new<G: GrtcChannel>(_token: Peri<'d, G>) -> Self {
        Self {
            number: G::NUMBER,
            _p: PhantomData,
        }
    }

    pub(crate) fn number(&self) -> usize {
        self.number
    }

    pub(crate) fn disable(&mut self) {
        let grtc = embassy_nrf::pac::GRTC;
        // Writing CCL alone disarms this channel, without stopping Embassy's GRTC.
        let low = grtc.cc(self.number).ccl().read();
        grtc.cc(self.number).ccl().write_value(low);
        grtc.events_compare(self.number).write_value(0);
    }

    pub fn set_compare(&mut self, timestamp: u64) {
        let cc = embassy_nrf::pac::GRTC.cc(self.number);

        debug_assert!(timestamp < (1u64 << 52), "GRTC timestamp exceeds 52 bits");
        embassy_nrf::pac::GRTC
            .events_compare(self.number)
            .write_value(0);
        // CCL disables comparison; writing CCH re-enables it.
        cc.ccl().write_value(timestamp as u32);
        cc.cch().write(|w| {
            w.set_cch(((timestamp >> 32) & 0xF_FFFF) as u32);
        });
    }
}

// Retain the complete 52-bit GRTC range and the fractional capture conversion.
pub(crate) type Timestamp = fixed::types::U52F12;

#[cfg(target_arch = "arm")]
pub(crate) type Timing = crate::hardware::api::clock::Timing<Timestamp>;

/// The 1 MHz TIMER10 both roles time a slot with.
#[cfg(target_arch = "arm")]
fn slot_timer(timer: Peri<'static, peripherals::TIMER10>) -> Timer<'static> {
    let mut timer = Timer::new(timer);

    // Work around the released HAL's 16 MHz assumption for TIMER10.
    // TIMER10 runs from 32 MHz: PRESCALER=5 gives a 1 MHz counter.
    const {
        debug_assert!(
            TIMER_TICKS_PER_US == 1,
            "update TIMER10 prescaler for the configured tick rate"
        );
    }
    timer.regs().prescaler().write(|w| w.set_prescaler(5));
    timer.regs().bitmode().write(|w| {
        w.set_bitmode(TIMER_BITMODE);
    });
    timer
}

/// TIMER capture is relative to the programmed whole-microsecond GRTC compare.
pub(crate) fn captured_timestamp(
    start: Timestamp,
    timer_ticks: u32,
    ratio: GrtcRatio,
) -> Option<Timestamp> {
    start.int().checked_add(ratio.timer_to_grtc(timer_ticks))
}

// Count/min/max/last microseconds: scheduled prewake -> handler, RX completion -> handler.
#[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
#[unsafe(no_mangle)]
pub static YIP_IRQ_LATENCY: [[core::sync::atomic::AtomicU32; 4]; 2] = [const {
    use core::sync::atomic::AtomicU32;
    [
        AtomicU32::new(0),
        AtomicU32::new(u32::MAX),
        AtomicU32::new(0),
        AtomicU32::new(0),
    ]
}; 2];
