use embassy_nrf::{
    Peri,
    timer::{Instance as TimerInstance, Timer},
};

use crate::config::*;
use crate::hardware::api::CentralClock;
use crate::params::ClockParams;

/// The central schedules every slot on TIMER alone.
pub(crate) struct Nrf52CentralClock {
    pub(crate) timer: Timer<'static>,
    central_timer: u32,
    params: ClockParams,
}

impl Nrf52CentralClock {
    /// Stop TIMER with SHUTDOWN: one that is only stopped keeps drawing current
    /// (nRF52840 anomaly 78). Use STOP only where the count must survive.
    fn shutdown_timer(&mut self) {
        self.timer.regs().tasks_shutdown().write_value(1);
    }

    pub(crate) fn new<T: TimerInstance>(timer: Peri<'static, T>) -> Self {
        Self {
            timer: super::slot_timer(timer),
            central_timer: 0,
            params: ClockParams::DEFAULT,
        }
    }
}

impl CentralClock for Nrf52CentralClock {
    fn configure(&mut self, params: ClockParams) {
        self.params = params;
    }

    fn start_central(&mut self) {
        self.timer.start();
    }

    fn stop_central(&mut self) {
        self.shutdown_timer();
        self.timer.clear();
        self.central_timer = 0;
    }

    fn set_next_slot_central(&mut self) -> u32 {
        let now_us = self.timer.cc(3).capture();
        let ts = self.central_timer;
        let radio_margin_us = TIMESLOT_MARGIN_US;
        let elapsed_us = now_us.wrapping_sub(ts);
        let slot_us = self.params.slot_us;
        let slot_diff = (elapsed_us + radio_margin_us).div_ceil(slot_us);
        let tx_start = ts.wrapping_add((slot_diff).wrapping_mul(slot_us));

        self.central_timer = tx_start;
        // Diagnostic event flags must belong to this reservation, not the previous TX.
        #[cfg(any(feature = "defmt", feature = "log"))]
        self.timer.regs().events_compare(0).write_value(0);
        self.timer.cc(0).write(tx_start);

        slot_diff
    }

    fn set_timeout_central(&mut self, bytes: usize) -> u32 {
        let p = self.params;
        let tx_ticks = p.addr_delay_ticks
            + p.header_ticks
            + (bytes as u32 + RADIO_CRC_LEN_BYTES) * p.ticks_per_byte;
        // Address deadline for the reply: once RX matches an ADDRESS, the
        // deadline is disarmed (see `configure_central`), so the reply's
        // airtime is not part of it. Replies start on hardware TXREADY.
        let rx_ticks = p.addr_delay_ticks;

        let timeout_ticks =
            tx_ticks + rx_ticks + p.ack_chain_delay_ticks + TIMEOUT_MARGIN_TIMER_TICKS;

        debug_assert!(
            timeout_ticks < us_to_timer_ticks32(p.slot_us) - TIMEOUT_MARGIN_TIMER_TICKS,
            "invalid timeout ticks"
        );

        self.timer
            .cc(1)
            .write(self.central_timer.wrapping_add(timeout_ticks));

        timeout_ticks
    }
}
