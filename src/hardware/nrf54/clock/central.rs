use embassy_nrf::{Peri, peripherals, timer::Timer};
use embassy_time::Instant;

use super::{GrtcCc, GrtcChannel, Timestamp};
use crate::config::*;
use crate::hardware::api::CentralClock;
use crate::params::ClockParams;

/// The central counts slots on the shared GRTC and times replies with TIMER10.
pub(crate) struct Nrf54CentralClock {
    pub(crate) grtc: GrtcCc<'static>,
    pub(crate) timer: Timer<'static>,
    ts: Timestamp,
    params: ClockParams,
    /// GRTC.TIMEOUT as the time driver left it, while the central has it raised.
    grtc_timeout: Option<u16>,
}

impl Nrf54CentralClock {
    pub(crate) fn new<G: GrtcChannel>(
        grtc: Peri<'static, G>,
        timer: Peri<'static, peripherals::TIMER10>,
    ) -> Self {
        Self {
            grtc: GrtcCc::new(grtc),
            timer: super::slot_timer(timer),
            ts: Timestamp::ZERO,
            params: ClockParams::DEFAULT,
            grtc_timeout: None,
        }
    }
}

impl CentralClock for Nrf54CentralClock {
    fn configure(&mut self, params: ClockParams) {
        self.params = params;
    }

    fn start_central(&mut self) {
        // Slots are counted from `ts` on the shared GRTC, which keeps running
        // while stopped. Restart the count from now, as nRF52 does by clearing
        // its slot timer; otherwise a start long after boot or a previous stop
        // truncates `now - ts` to u32 and schedules compares in the past.
        self.ts = Timestamp::from_num(Instant::now().as_micros());

        // The time driver lets SYSCOUNTER sleep a few LFCLK cycles after the
        // CPU does, and reading the time then waits about 10 us for it to wake.
        // Every slot handler reads the time, so keep SYSCOUNTER awake for a
        // whole slot. TIMEOUT is global to GRTC: raise it only, and restore it
        // on stop.
        let timeout = embassy_nrf::pac::GRTC.timeout();
        let current = timeout.read().value();
        if self.params.slot_lfclk_cycles > current {
            self.grtc_timeout.get_or_insert(current);
            timeout.write(|w| w.set_value(self.params.slot_lfclk_cycles));
        }
    }

    fn stop_central(&mut self) {
        if let Some(timeout) = self.grtc_timeout.take() {
            embassy_nrf::pac::GRTC
                .timeout()
                .write(|w| w.set_value(timeout));
        }
        self.grtc.disable();
        self.timer.stop();
        self.timer.clear();
    }

    fn set_next_slot_central(&mut self) -> u32 {
        let now_us = Instant::now().as_micros();
        let radio_margin_us = ISR_MARGIN_US;
        let elapsed_us = (now_us - self.ts.to_num::<u64>()) as u32;
        let slot_us = self.params.slot_us;
        let slot_diff = (elapsed_us + radio_margin_us).div_ceil(slot_us);
        let tx_start = self
            .ts
            .to_num::<u64>()
            .wrapping_add((slot_diff).wrapping_mul(slot_us) as u64);

        self.ts = Timestamp::from_num(tx_start);

        self.grtc.set_compare(tx_start);

        slot_diff
    }

    fn set_timeout_central(&mut self, bytes: usize) -> u32 {
        let p = self.params;
        let tx_ticks = p.addr_delay_ticks
            + p.header_ticks
            + (bytes as u32 + RADIO_CRC_LEN_BYTES) * p.ticks_per_byte;
        // Address deadline for the reply: a matched RXADDRESS stops TIMER10
        // (see `configure_central`), so the reply's airtime is not part of it.
        // Replies start on hardware TXREADY.
        let rx_ticks = p.addr_delay_ticks;

        let timeout_ticks =
            tx_ticks + rx_ticks + p.ack_chain_delay_ticks + TIMEOUT_MARGIN_TIMER_TICKS;
        debug_assert!(
            timeout_ticks < us_to_timer_ticks32(p.slot_us - TIMESLOT_MARGIN_US),
            "timeout_ticks: {}, slotsize timeout: {}",
            timeout_ticks,
            us_to_timer_ticks32(p.slot_us - TIMESLOT_MARGIN_US)
        );

        self.timer.cc(0).write(timeout_ticks);

        timeout_ticks
    }
}
