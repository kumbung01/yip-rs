use embassy_nrf::{
    Peri,
    rtc::{CompareChannel as RtcCc, Instance as RtcInstance, Interrupt, Rtc},
    timer::{Instance as TimerInstance, Timer},
};

use super::super::rtc_ratio::RtcRatio;
use super::{TIMESTAMP_MASK, Timestamp, Timing, captured_timestamp, rx_margin_us};
use crate::config::*;
use crate::hardware::api::PeripheralClock;
use crate::params::ClockParams;

/// The peripheral sleeps on RTC and times each RX window with TIMER.
pub(crate) struct Nrf52PeripheralClock {
    pub(crate) rtc: Rtc<'static>,
    pub(crate) timer: Timer<'static>,
    ts: Timestamp,
    hfclk_requested: bool,
    hfclk_startup_rtc_ticks: u32,
    pub(crate) ratio: RtcRatio,
    params: ClockParams,
}

impl Nrf52PeripheralClock {
    /// Stop TIMER with SHUTDOWN: one that is only stopped keeps drawing current
    /// (nRF52840 anomaly 78). Use STOP only where the count must survive.
    fn shutdown_timer(&mut self) {
        self.timer.regs().tasks_shutdown().write_value(1);
    }

    pub(crate) fn new<R, T>(rtc: Peri<'static, R>, timer: Peri<'static, T>) -> Self
    where
        R: RtcInstance,
        T: TimerInstance,
    {
        Self {
            rtc: Rtc::new(rtc, RTC_PRESCALE).expect("RTC init failed"),
            timer: super::slot_timer(timer),
            ts: Timestamp::default(),
            hfclk_requested: embassy_nrf::pac::CLOCK.hfclkrun().read().status(),
            hfclk_startup_rtc_ticks: 0,
            ratio: RtcRatio::nominal(),
            params: ClockParams::DEFAULT,
        }
    }
}

impl PeripheralClock for Nrf52PeripheralClock {
    type Timing = Timing;

    fn configure(&mut self, params: ClockParams) {
        self.params = params;
    }

    fn calibrate_hfclk(&mut self) {
        if self.params.keep_hfclk {
            // HFCLK never stops, so there is no cold start to measure.
            self.start_hfclk();
            while embassy_nrf::pac::CLOCK.hfclkstat().read().src()
                != embassy_nrf::pac::clock::vals::HfclkstatSrc::Xtal
            {}
            self.hfclk_startup_rtc_ticks = 0;
            return;
        }

        const TIMEOUT_TICKS: u32 = us_to_rtc_ticks(10_000) as u32;
        const SETTLE_TICKS: u32 = us_to_rtc_ticks(5_000) as u32 + 1;

        let clock = embassy_nrf::pac::CLOCK;
        self.rtc.enable();
        let stop_requested_at = self.rtc.read();
        clock.tasks_hfclkstop().write_value(1);
        while clock.hfclkstat().read().src() != embassy_nrf::pac::clock::vals::HfclkstatSrc::Rc {
            assert!(
                rtc_elapsed(self.rtc.read(), stop_requested_at) < TIMEOUT_TICKS,
                "HFCLK did not stop for calibration"
            );
            core::hint::spin_loop();
        }
        // Allow the crystal oscillation to decay before measuring a cold start.
        let stopped_at = self.rtc.read();
        while rtc_elapsed(self.rtc.read(), stopped_at) < SETTLE_TICKS {
            core::hint::spin_loop();
        }

        clock.events_hfclkstarted().write_value(0);
        let started_at = self.rtc.read();
        clock.tasks_hfclkstart().write_value(1);
        while clock.events_hfclkstarted().read() == 0 {
            assert!(
                rtc_elapsed(self.rtc.read(), started_at) < TIMEOUT_TICKS,
                "HFCLK startup timed out"
            );
            core::hint::spin_loop();
        }
        // Cover one RTC tick of quantization, then retain the 25% startup margin.
        let elapsed_ticks = rtc_elapsed(self.rtc.read(), started_at) + 1;
        self.hfclk_startup_rtc_ticks = elapsed_ticks + elapsed_ticks.div_ceil(4);
        #[cfg(feature = "defmt")]
        defmt::info!(
            "HFXO cold start ~{} us ({} RTC ticks, +1 quantization); scheduled margin {} us",
            elapsed_ticks as u64 * 1_000_000 / RTC_TICK_HZ as u64,
            elapsed_ticks,
            self.hfclk_startup_rtc_ticks as u64 * 1_000_000 / RTC_TICK_HZ as u64
        );
        self.rtc.disable();
        self.rtc.clear();
        if !self.hfclk_requested {
            clock.tasks_hfclkstop().write_value(1);
        }
    }

    fn start_hfclk(&mut self) {
        embassy_nrf::pac::CLOCK.tasks_hfclkstart().write_value(1);
        self.hfclk_requested = true;
    }

    fn stop_hfclk(&mut self) {
        if !self.params.keep_hfclk {
            embassy_nrf::pac::CLOCK.tasks_hfclkstop().write_value(1);
            self.hfclk_requested = false;
        }
    }

    fn start_peripheral(&mut self) {
        self.timer.cc(1).short_compare_clear();
        self.timer.cc(1).short_compare_stop();

        self.rtc.enable_event(Interrupt::Compare0);
        self.rtc.enable();
    }

    fn stop_peripheral(&mut self) {
        self.rtc.disable();
        self.rtc.disable_event(Interrupt::Compare0);

        self.shutdown_timer();
        self.timer.clear();
    }

    fn set_next_sync(&mut self) {
        let startup_ticks = if self.hfclk_requested {
            0
        } else {
            self.start_hfclk();
            self.hfclk_startup_rtc_ticks
        };

        // Every RTC-triggered window needs a fresh relative counter.
        self.shutdown_timer();
        self.timer.clear();

        let margin = RADIO_MARGIN_RTC_TICKS + startup_ticks;
        let rtc_now = self.rtc.read();

        // Arm the first scan after hardware setup headroom, not a scan period.
        self.ts = Timestamp::from_num(rtc_wrap(rtc_now.wrapping_add(margin)));

        self.rtc
            .set_compare(RtcCc::_0, self.ts.to_num::<u32>())
            .expect("rtc value must within 24bit");

        self.timer.cc(0).write(1);

        self.timer.cc(1).write(1 + self.params.sync_timeout_ticks);
    }

    fn set_next_hb_wake(&mut self, tm: &Timing) {
        let rtc_now = self.rtc.read();
        let elapsed_rtc = rtc_elapsed(rtc_now, tm.sync.to_num::<u32>());
        let wake_rtc = if elapsed_rtc >= 65_536 {
            // Wake promptly so next_slot can reject the expired anchor and rescan.
            rtc_wrap(rtc_now.wrapping_add(RADIO_MARGIN_RTC_TICKS))
        } else {
            let min_rtc = elapsed_rtc + RADIO_MARGIN_RTC_TICKS;
            let earliest_us = self.ratio.rtc_to_timer(min_rtc);
            let hb_us = tm.hb_loops * tm.loop_us;
            let periods = (earliest_us + tm.loop_us) / hb_us + 1;
            let mut prepare_us = periods * hb_us - tm.loop_us;
            if (tm.sync.frac() + self.ratio.timer_to_rtc(prepare_us)).to_num::<u32>() < min_rtc {
                prepare_us += hb_us;
            }
            let wake = tm.sync + self.ratio.timer_to_rtc(prepare_us);
            rtc_wrap(wake.to_num::<u32>())
        };

        self.rtc
            .set_compare(RtcCc::_0, wake_rtc)
            .expect("rtc value must within 24bit");
    }

    fn set_next_slot_peripheral(&mut self, tm: &Timing) -> Result<(u32, u32), ()> {
        let startup_ticks = if self.hfclk_requested {
            0
        } else {
            self.start_hfclk();
            self.hfclk_startup_rtc_ticks
        };
        // Reset before writing the next window's relative CC values.
        self.shutdown_timer();
        self.timer.clear();

        let rtc_now = self.rtc.read();
        let elapsed_rtc = rtc_elapsed(rtc_now, tm.sync.to_num::<u32>());

        // An expired reference or invalid loop requires synchronization again.
        if elapsed_rtc >= 65_536 || tm.loop_us == 0 {
            return Err(());
        }

        let rx_margin_us = rx_margin_us(
            self.ratio.rtc_to_timer(elapsed_rtc),
            tm.loop_us,
            self.params.relative_clock_ppm,
        );
        let rtc_margin = RADIO_MARGIN_RTC_TICKS + startup_ticks;
        debug_assert!(rtc_margin <= 65_536);
        let min_rtc = elapsed_rtc + rtc_margin;
        let distance_us = self
            .ratio
            .rtc_to_timer(min_rtc)
            .saturating_sub(self.ratio.fraction_to_timer(tm.sync.to_bits() as u32))
            .checked_add(rx_margin_us)
            .ok_or(())?;
        let mut loop_diff = distance_us.div_ceil(tm.loop_us).max(1);
        let start = 'window: {
            for _ in 0..4 {
                let start_us = loop_diff
                    .checked_mul(tm.loop_us)
                    .and_then(|us| us.checked_sub(rx_margin_us))
                    .ok_or(())?;
                let delta = self.ratio.timer_to_rtc(start_us);
                if (tm.sync.frac() + delta).to_num::<u32>() >= min_rtc {
                    break 'window Timestamp::from_bits(
                        (tm.sync + delta).to_bits() & TIMESTAMP_MASK,
                    );
                }
                loop_diff += 1;
            }
            return Err(());
        };

        self.ts = start;
        self.rtc
            .set_compare(RtcCc::_0, start.to_num::<u32>())
            .expect("rtc val must within 24 bit");

        let timer_cc = self.ratio.fraction_to_timer(start.to_bits() as u32).max(1);
        self.timer.cc(0).write(timer_cc);

        // Address deadline: the latest ADDRESS of a packet that left on time.
        // A matched ADDRESS stops TIMER (see `configure_rx`), and the radio
        // then always finishes the packet with CRCOK or CRCERROR, so the
        // window does not need to cover the packet's airtime.
        let timeout = self.params.addr_delay_ticks
            + TIMEOUT_MARGIN_TIMER_TICKS
            + us_to_timer_ticks64(2 * rx_margin_us) as u32;
        self.timer.cc(1).write(timer_cc + timeout);

        Ok((loop_diff, timeout))
    }

    fn update_sync(&mut self, tm: &mut Timing) -> UpdateResult {
        let Some(sync) = self
            .timer
            .cc(2)
            .read()
            .checked_sub(self.params.addr_delay_ticks)
        else {
            return UpdateResult::Failed;
        };

        tm.sync = captured_timestamp(self.ts, sync, self.ratio);

        UpdateResult::Updated
    }

    #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
    fn irq_latency(
        &self,
        _point: crate::hardware::api::clock::LatencyPoint,
    ) -> Option<(usize, u32)> {
        None
    }

    #[cfg(all(feature = "timing-diagnostics", target_arch = "arm"))]
    fn record_irq_latency(&self, _sample: (usize, u32)) {}
}
